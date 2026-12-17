/* 记录布局与 tools/fault_log.py 一致。故障入口不依赖 OS、串口、RTT 或 Flash 驱动。 */
#include "fault_log.h"
#include "flight_watchdog.h"
#include "bluetooth.h"
#include "bsp.h"
#include "task.h"
#include "stm32f4xx_flash.h"

#define LIVE 0x4C495645u
#define SEALED 0x464C5431u
#define GUARD 0xDEADBEEFu
#define SECTOR 0x08060000u
#define WORDS 1024u
#define EVENTS 224u
#define END_RAM 0x20016000u
#ifndef FAULT_TRACE_IRQ
#define FAULT_TRACE_IRQ 0
#endif
#ifndef FAULT_MINIMAL
#define FAULT_MINIMAL 0
#endif
/* 低 4 KiB 为记录，高 4 KiB 的底部存入口寄存器，其余为向下生长的应急栈。 */
__attribute__((section("FAULT_RETAIN"),zero_init,aligned(8)))
static volatile uint32_t rec[2048];
extern unsigned char Load$$LR$$LR_IROM1$$Length;
volatile uint32_t fault_archive_status; /* 0 无待写，1 成功，2 满，3 写错，4 校验错，5 芯片不匹配 */
static uint32_t active;
static const uint8_t prios[] = {START_TASK_PRIO,PPM_TASK_PRIO,MOTOR_TASK_PRIO,
    SENSOR_TASK_PRIO,BT_TASK_PRIO,OS_TASK_TMR_PRIO,OS_TASK_STAT_PRIO,OS_TASK_IDLE_PRIO};

static uint32_t crc(const volatile void *ptr, uint32_t size)
{
    const volatile uint8_t *p = ptr;
    uint32_t v = ~0u, bit;
    while (size--) {
        v ^= *p++;
        for (bit=0; bit<8; ++bit) v = (v>>1) ^ ((0u-(v&1u)) & 0xEDB88320u);
    }
    return ~v;
}

static void seal(void)
{
    rec[1] = crc(rec+3,4096u-12u);
    __DSB();
    rec[0] = SEALED;
    __DSB();
}

/* 仅在正常启动阶段写空白槽。先写内容、读回核验，最后写有效标记。 */
static int program(volatile uint32_t *dest, unsigned start, unsigned end)
{
    volatile uint8_t *d = (volatile uint8_t *)dest;
    volatile uint8_t *s = (volatile uint8_t *)rec;
    unsigned i;
    for (i=start; i<end; ++i) {
        if (s[i]!=0xffu && FLASH_ProgramByte((uint32_t)&d[i], s[i])!=FLASH_COMPLETE) return 0;
        if (d[i]!=s[i]) return 0;
    }
    return 1;
}

static unsigned archive(void)
{
    unsigned slot, n;
    volatile uint32_t *free_slot = 0;
    for (slot=0; slot<32; ++slot) {
        volatile uint32_t *d = (volatile uint32_t *)(SECTOR + slot*4096u);
        if (d[0]==SEALED && d[1]==rec[1] && crc(d+3,4084)==d[1]) {
            for (n=3; n<WORDS && d[n]==rec[n]; ++n) {}
            if (n==WORDS) return 1;
        }
        if (!free_slot && d[0]==~0u) {
            for (n=1; n<WORDS && d[n]==~0u; ++n) {}
            if (n==WORDS) free_slot=d;
        }
    }
    if (!free_slot) return 2;
    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP|FLASH_FLAG_OPERR|FLASH_FLAG_WRPERR|
                    FLASH_FLAG_PGAERR|FLASH_FLAG_PGPERR|FLASH_FLAG_PGSERR);
    n = program(free_slot,4,4096) && program(free_slot,0,4);
    FLASH_Lock();
    return n ? 1u : 3u;
}

static void boot_record(uint32_t reset)
{
    unsigned i;
    uint32_t seq=1, length=(uint32_t)&Load$$LR$$LR_IROM1$$Length;
    if (*(volatile uint16_t *)0x1FFF7A22u!=512u || (DBGMCU->IDCODE & 0xfffu)!=0x433u) {
        fault_archive_status=5; return;
    }
    if (rec[0]==LIVE && rec[3]==1 && rec[7]==~rec[4] &&
        (reset & (BSP_RESET_CAUSE_IWDG|BSP_RESET_CAUSE_WWDG)) &&
        !(reset & (BSP_RESET_CAUSE_POR|BSP_RESET_CAUSE_BOR))) {
        rec[6]=0; /* 看门狗只有最近运行快照，不推测 PC。 */
        seal();
    }
    if (rec[0]==SEALED) {
        if (rec[3]!=1 || crc(rec+3,4084)!=rec[1]) {
            fault_archive_status=4; return;
        }
        if (!rec[2]) rec[2]=reset | ((~reset & 0xffffu)<<16);
        fault_archive_status=archive();
        if (fault_archive_status!=1) return; /* 保留首份未归档证据供 SWD 导出。 */
    }
    for (i=0;i<32;i++) {
        const uint32_t *slot=(const uint32_t *)(SECTOR+i*4096u);
        if (slot[0]==SEALED && slot[4]>=seq) seq=slot[4]+1u;
    }
    for (i=0;i<WORDS;++i) rec[i]=0;
    rec[3]=1; rec[4]=seq; rec[5]=crc((const void *)0x08000000u,length);
    rec[7]=~seq; rec[8]=length; rec[9]=OS_TRACE_EN;
    rec[10]=0u; /* 保留旧记录的目标编号字段，正式固件编号为零。 */
    rec[11]=reset;
    rec[12]=FAULT_TRACE_IRQ; rec[13]=FAULT_MINIMAL;
    __DMB();
    rec[0]=LIVE;
    active=1;
}

void Fault_Boot(uint32_t reset)
{
    boot_record(reset);
    rec[1040]=fault_archive_status; /* 独立于故障寄存器区，便于下载器读取。 */
}

/* 事件：序号、微秒、类别、参数。调用方已屏蔽可访问内核的中断。 */
static void event(uint32_t kind,uint32_t value)
{
    uint32_t seq=rec[14];
    volatile uint32_t *e=rec+128+4*(seq%EVENTS);
    e[0]=0; e[1]=TIM5->CNT; e[2]=kind; e[3]=value;
    __DMB();
    e[0]=seq+1; rec[14]=seq+1;
}
void Fault_Switch(void)
{
    if (!active || FAULT_MINIMAL) return;
    rec[15]=OSTime; rec[16]=OSPrioCur; rec[17]=OSPrioHighRdy;
    if (OSPrioHighRdy<=5) rec[25+OSPrioHighRdy]=OSTime;
    event(1,(OSPrioCur<<8)|OSPrioHighRdy);
}
void Fault_Irq(uint32_t entering)
{
    uint32_t irq;
    if (!active || FAULT_MINIMAL) return;
    irq=__get_IPSR();
    rec[18]=irq; rec[19]=OSIntNesting;
    if (OSIntNesting>rec[20]) rec[20]=OSIntNesting;
    if (entering) {
        if (irq==44) {
            rec[21]++;
            /* 仅读 SR，CCR1 由原捕获处理路径消费。 */
            if (TIM2->SR & TIM_SR_CC1OF) rec[31]++;
        }
        if (irq==53) rec[22]++;
        if (irq==15) rec[23]++;
    }
    if (FAULT_TRACE_IRQ) event(entering?2:3,(OSIntNesting<<16)|irq);
    if (!entering) rec[19]=OSIntNesting-1u;
}

/* 空闲时每 20 tick 扫一个栈，每次最多检查 64 个字，按轮次累计。 */
void Fault_Scan(void)
{
    static uint32_t last,index,pos;
    uint32_t base,words,end,tick=OSTime;
    volatile uint32_t *out;
    OS_TCB *t;
    if (!active || FAULT_MINIMAL || tick-last<20u) return;
    last=tick;
    rec[70]=Bluetooth_GetRxFaultCount();
    rec[71]=tick;
    out=rec+80+index*5;
    if (index==8) {
        base=(uint32_t)OS_CPU_ExceptStk; words=((uint32_t)OS_CPU_ExceptStkBase-base)/4u;
        if (!pos) pos=1;
        out[0]=255;
    } else if (!index) {
        base=(uint32_t)StartTaskStk; words=START_TASK_STK;
        out[0]=START_TASK_PRIO;
    } else {
        t=OSTCBPrioTbl[prios[index]];
        if ((uint32_t)t<0x20000000u || (uint32_t)t>END_RAM-sizeof(*t) || ((uint32_t)t&3u)) goto next;
        base=(uint32_t)t->OSTCBStkBottom; words=t->OSTCBStkSize;
        out[0]=prios[index];
    }
    if (!words || words>4096 || (base&3u) || base<0x20000000u || base>END_RAM-words*4u) goto next;
    out[1]=base; out[2]=words*4u;
    end=pos+64u;
    while (pos<words && pos<end && ((volatile uint32_t *)base)[pos]==0) ++pos;
    if (pos==end && pos<words) { last=tick-19u; return; }
    if (index==8) --pos; /* 哨兵本身不可用。 */
    if (!out[4] || pos*4u<out[3]) out[3]=pos*4u;
    out[4]=tick;
next:
    if (OS_CPU_ExceptStk[0]!=GUARD) rec[24]=1;
    pos=0; index=(index+1)%9;
}

/* 汇编入口已经将原始上下文保存至高半区。先读取故障状态，再尝试访问栈。 */
void Fault_Capture(void)
{
    uint32_t i,sp,exc,bytes,flags;
    if (active && rec[0]==LIVE) {
        active=0;
        rec[6]=rec[1024+15];
        for (i=0;i<16;++i) rec[32+i]=rec[1024+i];
        flags=SCB->CFSR;
        rec[48]=flags; rec[49]=SCB->HFSR;
        rec[50]=SCB->BFAR; rec[51]=SCB->MMFAR;
        rec[52]=SCB->ICSR; rec[53]=SCB->SHCSR;
        rec[54]=SCB->DFSR; rec[55]=SCB->AFSR;
        rec[56]=*(volatile uint32_t *)0xE000EF34u;
        rec[57]=OSTime; rec[58]=OSPrioCur; rec[59]=OSPrioHighRdy;
        rec[60]=OSIntNesting; rec[61]=OSLockNesting; rec[62]=OSRunning;
        rec[63]=(uint32_t)OSTCBCur; rec[64]=(uint32_t)OSTCBHighRdy;
        rec[65]=OSCtxSwCtr; rec[66]=OSRdyGrp;
        rec[67]=OS_CPU_ExceptStk[0]; rec[68]=TIM5->CNT;
        rec[125]=NVIC->IABR[0]; rec[126]=NVIC->IABR[1]; rec[127]=NVIC->IABR[2];
        exc=rec[40]; sp=(exc&4u)?rec[42]:rec[41];
        bytes=(exc&16u)?32u:104u;
        /* M4F 基本和扩展帧的 R0 至 xPSR 均位于帧首。压栈、出栈、延迟保存异常时禁读。 */
        if (((exc|16u)==0xFFFFFFF1u || (exc|16u)==0xFFFFFFF9u || (exc|16u)==0xFFFFFFFDu)
            && !(flags&0x3838u) && !(sp&3u) && sp>=0x20000000u && sp<=END_RAM-bytes) {
            uint32_t low=0, high=0;
            if (exc&4u) {
                for (i=0;i<8;i++) {
                    volatile uint32_t *s=rec+80+5*i;
                    if (s[0]==OSPrioCur && s[4]) {low=s[1]; high=low+s[2]; break;}
                }
            } else if (OSRunning) {
                low=(uint32_t)OS_CPU_ExceptStk;
                high=(uint32_t)OS_CPU_ExceptStkBase;
            }
            if (!low || (sp>=low && sp+bytes<=high)) {
                for (i=0;i<8;++i) rec[72+i]=((volatile uint32_t *)sp)[i];
                rec[69]=low?2u:1u; /* 1 仅知 SRAM 界限，2 已核对所属栈。 */
            }
        }
        seal();
        if (!FlightWatchdog_IsStarted()) NVIC_SystemReset();
    }
    /* 归档期间再次故障时不覆盖首份证据，也不反复主动复位。 */
    for (;;) { __NOP(); }
}
