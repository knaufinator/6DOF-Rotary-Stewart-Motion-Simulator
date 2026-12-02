// The LCD_CAM + GDMA transport of the stream engine (DESIGN-STREAM-ENGINE.md 2.3, 2.7, 4.2),
// stage S1: taken out of the stage-1 probe (R14Probe.cpp) with its numbers unchanged.
//   LCD_CAM i80, 16 bit, always out, PLL160M / 40 / 2: one 16-bit word every 0.5 us.
//   GDMA (AHB, transmit), burst 16, owner check off; kRing data descriptors and two idle
//   descriptors, each idle ON ITS OWN BUFFER (the probe had both on one all-low block): the
//   idle a chain falls into can then hold the DIR word of that chain's tail.
//   Byte order: lcd_byte_order and lcd_8bits_order are both written at open (option 4 sets
//   the first, the second is always 0); which memory bit an LCD line then plays is measured
//   by COM:PRB STREAM WALK, not assumed.
//   Descriptor address: with option 1 every data descriptor carries the end-of-frame flag
//   and eof_desc() names the data block the DMA read to its end last.
// This file knows nothing of chains or pulses: who links what and when is the caller's
// (r14probe::Chain, r14stream::Chain). No locking here; the caller's rules apply.
// S1 routes LCD lines to the three free module pads only (IO3, IO45, IO46: no net on the R14
// board); route() refuses every other pad, so nothing of this reaches a STEP or DIR pin.
#pragma once
#include <cstdint>
#include "hal/dma_types.h"
#include "hal/gdma_ll.h"
#include "hal/lcd_ll.h"
#include "soc/lcd_cam_struct.h"

struct gdma_channel_t;
namespace r14lcd {
constexpr int kRing=16;                // data blocks
constexpr int kIdleX=kRing,kIdleY=kRing+1,kDescs=kRing+2;
constexpr int kLines=16;               // LCD data lines
constexpr uint32_t kEof=1,kWriteBack=2,kSwapBytes=4;      // options of open()
struct Transport {
    bool bus=false,connected=false;
    int words=0;uint32_t options=0;int ch=0;
    uint16_t* blk[kDescs]={};         // one allocation each (2 kB at 1000 words: fits a fragmented heap)
    dma_descriptor_t* desc=nullptr;   // kDescs
    gdma_channel_t* dma=nullptr;
};
extern Transport hw;

// words: 500, 1000 or 2000 in a block. 0: open (every buffer zero, nothing started, no pad
// connected). Else the step that failed (1 memory, 5 DMA channel, 6 its connection, 7 its
// settings); the caller then calls halt() and release().
int open(int words,uint32_t options);
// Memory the next open() takes its blocks from before it asks the heap (internal RAM, DMA
// capable, aligned to 4 bytes, the caller's for as long as the transport is open). A block
// taken from it is never freed. lend(nullptr,0) ends it. Only while the transport is closed.
void lend(void* mem,uint32_t bytes);
// How many blocks of the open transport stand in lent memory.
int lent_blocks();
// Descriptors as at rest (every data block to kIdleY, each idle to itself), both idle
// buffers filled with idle_word, DMA started on kIdleX. The LCD is stopped and reset first
// and is not started: go() does that, at the time the caller takes as the origin of its slots.
void start(uint16_t idle_word);
inline void go(){lcd_ll_start(LCD_LL_GET_HW(0));}
// LCD stopped, DMA channel given back. Then the caller takes its pads away; then release():
// LCD_CAM reset and unclocked, memory freed.
void halt();
void release();
// LCD line 0..15 on one of the three free module pads. False: not such a pad, or no such line.
bool route(int gpio,int line);
void lcd_stop();                      // the LCD alone (the DMA stands)
void hard_reset();                    // LCD and DMA reset in the middle of whatever plays

inline uint16_t* block(int d){return hw.blk[d];}
inline void link(int d,int next){hw.desc[d].next=&hw.desc[next];}
// The descriptor of block d, whole: its buffer, its length, the end-of-frame flag (data
// blocks, option 1) and its link.
inline void describe(int d,int next) {
    dma_descriptor_t& x=hw.desc[d];
    x.dw0.size=uint32_t(hw.words)*2;x.dw0.length=uint32_t(hw.words)*2;x.dw0.err_eof=0;
    x.dw0.suc_eof=(d<kRing && (hw.options&kEof))?1:0;x.dw0.owner=1;
    x.buffer=hw.blk[d];x.next=&hw.desc[next];
}
// Every word of the buffer of d.
inline void fill(int d,uint16_t word){uint16_t* b=hw.blk[d];for(int i=0;i<hw.words;++i)b[i]=word;}
// The raw transmit events of the DMA and the raw LCD events since the last call (cleared).
inline uint32_t dma_events() {
    gdma_dev_t* g=GDMA_LL_GET_HW(0);
    const uint32_t f=gdma_ll_tx_get_interrupt_status(g,uint32_t(hw.ch),true);
    if(f)gdma_ll_tx_clear_interrupt_status(g,uint32_t(hw.ch),f);
    return f;
}
inline uint32_t lcd_events() {
    const uint32_t l=LCD_CAM.lc_dma_int_raw.val;
    if(l)lcd_ll_clear_interrupt_status(LCD_LL_GET_HW(0),l);
    return l;
}
// The end-of-frame event alone (the other event bits stay for dma_events()).
inline bool eof_event(){return (gdma_ll_tx_get_interrupt_status(GDMA_LL_GET_HW(0),uint32_t(hw.ch),true)&GDMA_LL_EVENT_TX_EOF)!=0;}
inline void eof_clear(){gdma_ll_tx_clear_interrupt_status(GDMA_LL_GET_HW(0),uint32_t(hw.ch),GDMA_LL_EVENT_TX_EOF);}
// The descriptor the DMA register eof_des_addr names: 0..kDescs-1, or -1 (no descriptor of
// this table: nothing read to an end yet, or a torn value).
inline int eof_desc() {
    const uint32_t a=gdma_ll_tx_get_eof_desc_addr(GDMA_LL_GET_HW(0),uint32_t(hw.ch)),base=uint32_t(uintptr_t(hw.desc));
    const uint32_t off=a-base;
    if(a<base || off%sizeof(dma_descriptor_t) || off/sizeof(dma_descriptor_t)>=uint32_t(kDescs))return -1;
    return int(off/sizeof(dma_descriptor_t));
}
// Build 20: the end-of-frame event as an interrupt. eof_hook() installs the interrupt of
// the DMA channel on the core of the caller (once for a channel; it goes with the channel at
// halt()) and leaves it off; eof_irq() turns the one event on and off, from any core. fn is
// called in the interrupt, once for every data block read to its end, and returns true when
// a task was woken. The handler clears the end-of-frame event alone (eof_desc() is not
// touched). dma_events() still clears every event it finds: one it clears before the CPU
// has taken the interrupt is not delivered, so the caller must not depend on every one.
typedef bool (*EofFn)();
bool eof_hook(EofFn fn);
inline void eof_irq(bool on){gdma_ll_tx_enable_interrupt(GDMA_LL_GET_HW(0),uint32_t(hw.ch),GDMA_LL_EVENT_TX_EOF,on);}
// The two byte order bits as the register holds them: bit 0 lcd_byte_order, bit 1 lcd_8bits_order.
inline uint32_t byte_order(){return uint32_t(LCD_CAM.lcd_user.lcd_byte_order)|(uint32_t(LCD_CAM.lcd_user.lcd_8bits_order)<<1);}
}
