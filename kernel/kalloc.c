// Physical memory allocator, for user processes,
// kernel stacks, page-table pages,
// and pipe buffers. Allocates whole 4096-byte pages.

#include "types.h"
#include "param.h"
#include "memlayout.h"
#include "spinlock.h"
#include "riscv.h"
#include "defs.h"

void freerange(void *pa_start, void *pa_end);

extern char end[]; // first address after kernel.
                   // defined by kernel.ld.

struct run {
  struct run *next;
};

// 将原来的单个kmem结构体改为每个CPU一个的数组
struct kmem {
  struct spinlock lock;
  struct run *freelist;
};

struct kmem kmems[NCPU];

void
kinit()
{
  for(int i = 0; i < NCPU; i++) {
    initlock(&kmems[i].lock, "kmem");
  }

  freerange(end, (void*)PHYSTOP);
}

void
freerange(void *pa_start, void *pa_end)
{
  char *p;
  p = (char*)PGROUNDUP((uint64)pa_start);

  // 将物理页轮询分配给所有CPU的空闲链表
  // P.S.：此函数在kinit中单线程调用，不加锁也是OK的
  int i = 0;
  for(; p + PGSIZE <= (char*)pa_end; p += PGSIZE) {
    struct run *r = (struct run*)p;
    
    // 将页面 'p' 添加到 CPU 'i' 的 freelist 头部
    r->next = kmems[i].freelist;
    kmems[i].freelist = r;
    
    // 切换到下一个 CPU
    i = (i + 1) % NCPU;
  }
}

// Free the page of physical memory pointed at by v,
// which normally should have been returned by a
// call to kalloc().  (The exception is when
// initializing the allocator; see kinit above.)
void
kfree(void *pa)
{
  struct run *r;

  if(((uint64)pa % PGSIZE) != 0 || (char*)pa < end || (uint64)pa >= PHYSTOP)
    panic("kfree");

  // Fill with junk to catch dangling refs.
  memset(pa, 1, PGSIZE);

  r = (struct run*)pa;
  
  // 关中断以安全调用 cpuid()
  push_off();
  int id = cpuid();
  pop_off();

  // 获取当前CPU的锁，并将页面添加到其freelist
  acquire(&kmems[id].lock);
  r->next = kmems[id].freelist;
  kmems[id].freelist = r;
  release(&kmems[id].lock);
}

// Allocate one 4096-byte page of physical memory.
// Returns a pointer that the kernel can use.
// Returns 0 if the memory cannot be allocated.
void *
kalloc(void)
{
  struct run *r;

  push_off();
  int id = cpuid();
  pop_off();
  // 首先尝试从当前CPU的freelist分配
  acquire(&kmems[id].lock);
  r = kmems[id].freelist;
  if(r)
    kmems[id].freelist = r->next;
  release(&kmems[id].lock);

  if(r) {
    memset((char*)r, 5, PGSIZE); // fill with junk
    return (void*)r;
  }

  // 如果当前CPU没有，则从其他CPU窃取
  for(int i = 0; i < NCPU; i++) {
    if(i == id)
      continue;
    
    acquire(&kmems[i].lock);
    r = kmems[i].freelist;
    if(r)
      kmems[i].freelist = r->next;
    release(&kmems[i].lock);

    if(r) {
      memset((char*)r, 5, PGSIZE); // fill with junk
      return (void*)r;
    }
  }

  return 0;
}