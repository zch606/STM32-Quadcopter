    PRESERVE8
    THUMB
    AREA |.text|, CODE, READONLY
    IMPORT Fault_Capture
    EXPORT HardFault_Handler
    EXPORT MemManage_Handler
    EXPORT BusFault_Handler
    EXPORT UsageFault_Handler
; 不压栈。先保存原始寄存器和异常返回值，再切换到保留区顶端。
HardFault_Handler
MemManage_Handler
BusFault_Handler
UsageFault_Handler
    LDR     R0, =0x20017000
    STMIA   R0!, {R4-R11}
    STR     LR, [R0, #0]
    MRS     R1, MSP
    STR     R1, [R0, #4]
    MRS     R1, PSP
    STR     R1, [R0, #8]
    MRS     R1, PRIMASK
    CPSID   I
    STR     R1, [R0, #12]
    MRS     R1, BASEPRI
    STR     R1, [R0, #16]
    MRS     R1, FAULTMASK
    STR     R1, [R0, #20]
    MRS     R1, CONTROL
    STR     R1, [R0, #24]
    MRS     R1, IPSR
    STR     R1, [R0, #28]
    LDR     R1, =0x20018000
    MSR     MSP, R1
    ISB
    B       Fault_Capture
    LTORG
    END
