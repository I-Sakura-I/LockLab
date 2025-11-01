#include "types.h"
#include "param.h"
#include "spinlock.h"
#include "sleeplock.h"
#include "riscv.h"
#include "defs.h"
#include "fs.h"
#include "buf.h"

#define NUM_BUCKETS 13

struct {
  // 每个桶一个自旋锁
  struct spinlock bucket_locks[NUM_BUCKETS];
  // 缓存区数组
  struct buf buf[NBUF];

  // 哈希桶，每个桶是一个双向链表
  struct buf buckets[NUM_BUCKETS];
  // 记录每个桶中空闲(refcnt==0)的缓存块数量
  int free_count[NUM_BUCKETS];
} bcache;


static void list_add_mru(struct buf *list_head, struct buf *buffer) {
  buffer->prev = list_head;
  buffer->next = list_head->next;
  list_head->next->prev = buffer;
  list_head->next = buffer;
}

static void list_add_lru(struct buf *list_head, struct buf *buffer) {
  buffer->prev = list_head->prev;
  buffer->next = list_head;
  list_head->prev->next = buffer;
  list_head->prev = buffer;
}

// 从链表尾部弹出一个空闲的缓存块
static struct buf* evict_lru_buffer(struct buf *list_head) {
  struct buf *b;
  // 从尾部向前搜索
  for(b = list_head->prev; b != list_head; b = b->prev) {
    if(b->refcnt == 0) {
      // 找到了一个空闲块，将其从链表移除
      b->prev->next = b->next;
      b->next->prev = b->prev;
      return b;
    }
  }
  return 0; // 未找到
}

void
binit(void)
{
  struct buf *b;
  int i;

  // 初始化所有桶锁和空闲计数
  for(i = 0; i < NUM_BUCKETS; i++) {
    initlock(&bcache.bucket_locks[i], "bcache");
    bcache.free_count[i] = 0;
  }

  // 初始化所有桶的链表头
  for(i = 0; i < NUM_BUCKETS; i++) {
    bcache.buckets[i].prev = &bcache.buckets[i];
    bcache.buckets[i].next = &bcache.buckets[i];
  }

  // 将所有缓存块均匀分配到各个桶中
  for(i = 0; i < NBUF; i++){
    b = &bcache.buf[i];
    initsleeplock(&b->lock, "buffer");
    int bucket_index = i % NUM_BUCKETS;
    // 初始时，添加到链表头部
    list_add_mru(&bcache.buckets[bucket_index], b);
    bcache.free_count[bucket_index]++;
  }
}

static struct buf*
bget(uint dev, uint blockno)
{
  struct buf *b;
  int bucket_index = blockno % NUM_BUCKETS; // 计算哈希桶索引

  acquire(&bcache.bucket_locks[bucket_index]);

  for(b = bcache.buckets[bucket_index].next; b != &bcache.buckets[bucket_index]; b = b->next){
    if(b->dev == dev && b->blockno == blockno){
      // 缓存命中
      if(b->refcnt == 0) {
        bcache.free_count[bucket_index]--; // 从空闲转为使用
      }
      b->refcnt++;
      release(&bcache.bucket_locks[bucket_index]);
      acquiresleep(&b->lock);
      return b;
    }
  }

  // 缓存未命中。
  // 检查当前桶是否有空闲块。
  if(bcache.free_count[bucket_index] == 0) {
    // 当前桶已满，需要从其他桶 窃取
    int richest_bucket = 0;
    int max_free = 0;

    // 找到拥有最多空闲块的桶
    for (int i = 0; i < NUM_BUCKETS; ++i) {
      if (bcache.free_count[i] > max_free) {
        max_free = bcache.free_count[i];
        richest_bucket = i;
      }
    }

    if(max_free == 0) {
      panic("bget: no free buffers"); // 所有桶都没有空闲块
    }

    acquire(&bcache.bucket_locks[richest_bucket]);

    int num_to_steal = bcache.free_count[richest_bucket] / 2;
    bcache.free_count[bucket_index] += num_to_steal;
    bcache.free_count[richest_bucket] -= num_to_steal;

    // 从 richest_bucket 弹出空闲块，并加入到当前桶的尾部
    for(int i = 0; i < num_to_steal; ++i) {
      struct buf* stolen = evict_lru_buffer(&bcache.buckets[richest_bucket]);
      if(stolen) {
        list_add_lru(&bcache.buckets[bucket_index], stolen);
      } else {
        // 如果 evict 失败，回滚计数
        bcache.free_count[bucket_index]--;
        bcache.free_count[richest_bucket]++;
      }
    }
    
    release(&bcache.bucket_locks[richest_bucket]);
    // 继续持有 bucket_locks[bucket_index]
  }

  // 此时 bucket_index 桶必然有空闲块
  // 从尾部 (LRU) 查找一个空闲块进行重用
  for(b = bcache.buckets[bucket_index].prev; b != &bcache.buckets[bucket_index]; b = b->prev){
    if(b->refcnt == 0) {
      bcache.free_count[bucket_index]--;
      b->dev = dev;
      b->blockno = blockno;
      b->valid = 0;
      b->refcnt = 1;
      
      release(&bcache.bucket_locks[bucket_index]);
      
      acquiresleep(&b->lock);
      return b;
    }
  }
  
  // 如果 freenum > 0 但未找到空闲块，说明
  // free_count 计数与实际情况不符
  panic("bget: cache state inconsistent");
}

// 返回一个包含指定块内容的、锁定的缓存块。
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

// 将缓存块 b 的内容写入磁盘。
// 调用者必须持有 b->lock。
void
bwrite(struct buf *b)
{
  if(!holdingsleep(&b->lock))
    panic("bwrite");
  virtio_disk_rw(b, 1);
}

// 释放一个锁定的缓存块。
// 将其移动到 MRU 列表的头部。
void
brelse(struct buf *b)
{
  if(!holdingsleep(&b->lock))
    panic("brelse");

  releasesleep(&b->lock); // 释放睡眠锁

  int bucket_index = b->blockno % NUM_BUCKETS;
  acquire(&bcache.bucket_locks[bucket_index]); // 获取桶的自旋锁

  b->refcnt--;
  if (b->refcnt == 0) {
    // 缓存块变为空闲
    
    b->next->prev = b->prev;
    b->prev->next = b->next;
    
    list_add_mru(&bcache.buckets[bucket_index], b);
    
    bcache.free_count[bucket_index]++;
  }
  
  release(&bcache.bucket_locks[bucket_index]);
}

// 增加一个缓存块的引用计数
void
bpin(struct buf *b) {
  int bucket_index = b->blockno % NUM_BUCKETS;
  acquire(&bcache.bucket_locks[bucket_index]);
  b->refcnt++;
  release(&bcache.bucket_locks[bucket_index]);
}

// 减少一个缓存块的引用计数
void
bunpin(struct buf *b) {
  int bucket_index = b->blockno % NUM_BUCKETS;
  acquire(&bcache.bucket_locks[bucket_index]);
  b->refcnt--;
  release(&bcache.bucket_locks[bucket_index]);
}