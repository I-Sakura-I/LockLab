// Buffer cache.
//
// The buffer cache is a linked list of buf structures holding
// cached copies of disk block contents.  Caching disk blocks
// in memory reduces the number of disk reads and also provides
// a synchronization point for disk blocks used by multiple processes.
//
// Interface:
// * To get a buffer for a particular disk block, call bread.
// * After changing buffer data, call bwrite to write it to disk.
// * When done with the buffer, call brelse.
// * Do not use the buffer after calling brelse.
// * Only one process at a time can use a buffer,
//     so do not keep them longer than necessary.


#include "types.h"
#include "param.h"
#include "spinlock.h"
#include "sleeplock.h"
#include "riscv.h"
#include "defs.h"
#include "fs.h"
#include "buf.h"

#define NBUCKETS 13

struct {
  // 每个哈希桶一个锁
  struct spinlock lock[NBUCKETS];
  struct buf buf[NBUF];

  // 哈希桶的头节点
  struct buf hashbucket[NBUCKETS];
} bcache;

static uint
hash(uint blockno)
{
  return blockno % NBUCKETS;
}

void
binit(void)
{
  struct buf *b;

  
  // 初始化 NBUCKETS 个桶锁
  for(int i = 0; i < NBUCKETS; i++){
    initlock(&bcache.lock[i], "bcache_bucket");
  }

  // 初始化 NBUCKETS 个哈希桶链表头
  for(int i = 0; i < NBUCKETS; i++){
    bcache.hashbucket[i].prev = &bcache.hashbucket[i];
    bcache.hashbucket[i].next = &bcache.hashbucket[i];
  }

  // 将所有 NBUF 个缓冲区链接到第一个桶
  for(b = bcache.buf; b < bcache.buf+NBUF; b++){
    b->next = bcache.hashbucket[0].next;
    b->prev = &bcache.hashbucket[0];
    initsleeplock(&b->lock, "buffer");
    bcache.hashbucket[0].next->prev = b;
    bcache.hashbucket[0].next = b;
    
    // 初始化时设置 blockno 为 0，dev 为 0，valid 为 0
    b->blockno = 0; 
    b->dev = 0;
    b->valid = 0;
    b->refcnt = 0;
  }
}

// Look through buffer cache for block on device dev.
// If not found, allocate a buffer.
// In either case, return locked buffer.
static struct buf*
bget(uint dev, uint blockno)
{
  struct buf *b;
  
  int i = hash(blockno); // 计算目标桶

retry:
  acquire(&bcache.lock[i]);

  // 搜索哈希桶
  // Is the block already cached?
  for(b = bcache.hashbucket[i].next; b != &bcache.hashbucket[i]; b = b->next){
    if(b->dev == dev && b->blockno == blockno){
      b->refcnt++;
      release(&bcache.lock[i]);
      acquiresleep(&b->lock);
      return b;
    }
  }

  // 未命中：在 bcache.buf 数组中查找一个 refcnt==0 的块

  for(b = bcache.buf; b < bcache.buf + NBUF; b++) {
    if(b->refcnt == 0) {
      // 找到一个空闲块 b
      int j = hash(b->blockno); // 计算 b 当前所在的桶

      if(i == j) {
        // 空闲块 b 就在我们已经锁住的桶 i 中，无需额外加锁，直接重用

        b->dev = dev;
        b->blockno = blockno;
        b->valid = 0;
        b->refcnt = 1;
        
        release(&bcache.lock[i]);
        acquiresleep(&b->lock);
        return b;
      
      } else {
        // 空闲块 b 在 另一个桶 j 中，必须按顺序获取锁以避免死锁
        
        if (i < j) {
          acquire(&bcache.lock[j]);
          // 此时持有 i 和 j
        } else { // i > j
          // 释放 i, 按顺序获取 j, i
          release(&bcache.lock[i]);
          acquire(&bcache.lock[j]);
          acquire(&bcache.lock[i]);

          // 重新获取锁后，检查竞争
          // b 是否已被用了
          if(b->refcnt != 0) {
            release(&bcache.lock[i]);
            release(&bcache.lock[j]);
            goto retry; // 重试整个 bget
          }
          // 目标块是否已被缓存了
          struct buf *b_check;
          for(b_check = bcache.hashbucket[i].next; b_check != &bcache.hashbucket[i]; b_check = b_check->next){
            if(b_check->dev == dev && b_check->blockno == blockno){
              b_check->refcnt++;
              release(&bcache.lock[i]);
              release(&bcache.lock[j]);
              acquiresleep(&b_check->lock);
              return b_check;
            }
          }
        }

        // 此时我们安全地持有了 lock[i] 和 lock[j]
        
        // 从桶 j 解链
        b->prev->next = b->next;
        b->next->prev = b->prev;
        release(&bcache.lock[j]); // 释放桶 j 的锁

        // 更新 b 并将其链接到桶 i
        b->dev = dev;
        b->blockno = blockno;
        b->valid = 0;
        b->refcnt = 1;
        
        b->next = bcache.hashbucket[i].next;
        b->prev = &bcache.hashbucket[i];
        bcache.hashbucket[i].next->prev = b;
        bcache.hashbucket[i].next = b;
        
        release(&bcache.lock[i]);
        acquiresleep(&b->lock);
        return b;
      }
    }
  }
  
  release(&bcache.lock[i]);
  panic("bget: no buffers");
}

// Return a locked buf with the contents of the indicated block.
struct buf*
bread(uint dev, uint blockno)
{
  struct buf *b;

  b = bget(dev, blockno);
  if(!b->valid) {
    virtio_disk_rw(b, 0);
    b->valid = 1;
  }
  return b;
}

// Write b's contents to disk.  Must be locked.
void
bwrite(struct buf *b)
{
  if(!holdingsleep(&b->lock))
    panic("bwrite");
  virtio_disk_rw(b, 1);
}

// Release a locked buffer.
// Move to the head of the most-recently-used list.
void
brelse(struct buf *b)
{
  if(!holdingsleep(&b->lock))
    panic("brelse");

  releasesleep(&b->lock);

  // 废除 LRU 链表，现在只需要获取桶锁并减少 refcnt
  int i = hash(b->blockno);
  acquire(&bcache.lock[i]);
  b->refcnt--;
  release(&bcache.lock[i]);
}

void
bpin(struct buf *b) {
  int i = hash(b->blockno);
  acquire(&bcache.lock[i]);
  b->refcnt++;
  release(&bcache.lock[i]);
}

void
bunpin(struct buf *b) {
  int i = hash(b->blockno);
  acquire(&bcache.lock[i]);
  b->refcnt--;
  release(&bcache.lock[i]);
}