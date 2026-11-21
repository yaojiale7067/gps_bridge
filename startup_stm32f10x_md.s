;*******************************************************************************
;* File    : startup_stm32f10x_md.s
;* Target  : STM32F103 medium density (64KB / 128KB Flash), Cortex-M3
;* Note    : Self-contained vector table + reset flow.
;*           SystemInit is a WEAK import: if the project contains
;*           system_stm32f10x.c it gets called, otherwise we jump straight
;*           to main and board.c::clock_config() sets up the clock.
;*           All handlers are WEAK; a C function with the same name overrides.
;*           Kept pure ASCII so armasm never chokes on source encoding.
;*******************************************************************************

Stack_Size      EQU     0x00000800              ; 2KB stack, this project uses far less

                AREA    STACK, NOINIT, READWRITE, ALIGN=3
Stack_Mem       SPACE   Stack_Size
__initial_sp


Heap_Size       EQU     0x00000200              ; no malloc used; kept for the C library

                AREA    HEAP, NOINIT, READWRITE, ALIGN=3
__heap_base
Heap_Mem        SPACE   Heap_Size
__heap_limit

                PRESERVE8
                THUMB


; ------------------------------------------------------------------------------
; Vector table, mapped to address 0 after reset
; ------------------------------------------------------------------------------
                AREA    RESET, DATA, READONLY
                EXPORT  __Vectors
                EXPORT  __Vectors_End
                EXPORT  __Vectors_Size

__Vectors       DCD     __initial_sp                     ; initial stack pointer
                DCD     Reset_Handler                    ; reset
                DCD     NMI_Handler                      ; NMI
                DCD     HardFault_Handler                ; hard fault
                DCD     MemManage_Handler                ; MPU fault
                DCD     BusFault_Handler                 ; bus fault
                DCD     UsageFault_Handler               ; usage fault
                DCD     0
                DCD     0
                DCD     0
                DCD     0
                DCD     SVC_Handler                      ; supervisor call
                DCD     DebugMon_Handler                 ; debug monitor
                DCD     0
                DCD     PendSV_Handler                   ; pendable request
                DCD     SysTick_Handler                  ; system tick

                ; peripheral interrupts, IRQ 0 .. 42
                DCD     WWDG_IRQHandler                  ; 0
                DCD     PVD_IRQHandler                   ; 1
                DCD     TAMPER_IRQHandler                ; 2
                DCD     RTC_IRQHandler                   ; 3
                DCD     FLASH_IRQHandler                 ; 4
                DCD     RCC_IRQHandler                   ; 5
                DCD     EXTI0_IRQHandler                 ; 6
                DCD     EXTI1_IRQHandler                 ; 7
                DCD     EXTI2_IRQHandler                 ; 8
                DCD     EXTI3_IRQHandler                 ; 9
                DCD     EXTI4_IRQHandler                 ; 10
                DCD     DMA1_Channel1_IRQHandler         ; 11
                DCD     DMA1_Channel2_IRQHandler         ; 12
                DCD     DMA1_Channel3_IRQHandler         ; 13
                DCD     DMA1_Channel4_IRQHandler         ; 14
                DCD     DMA1_Channel5_IRQHandler         ; 15
                DCD     DMA1_Channel6_IRQHandler         ; 16
                DCD     DMA1_Channel7_IRQHandler         ; 17
                DCD     ADC1_2_IRQHandler                ; 18
                DCD     USB_HP_CAN1_TX_IRQHandler        ; 19
                DCD     USB_LP_CAN1_RX0_IRQHandler       ; 20
                DCD     CAN1_RX1_IRQHandler              ; 21
                DCD     CAN1_SCE_IRQHandler              ; 22
                DCD     EXTI9_5_IRQHandler               ; 23
                DCD     TIM1_BRK_IRQHandler              ; 24
                DCD     TIM1_UP_IRQHandler               ; 25
                DCD     TIM1_TRG_COM_IRQHandler          ; 26
                DCD     TIM1_CC_IRQHandler               ; 27
                DCD     TIM2_IRQHandler                  ; 28
                DCD     TIM3_IRQHandler                  ; 29  <- soft-uart sampling
                DCD     TIM4_IRQHandler                  ; 30
                DCD     I2C1_EV_IRQHandler               ; 31
                DCD     I2C1_ER_IRQHandler               ; 32
                DCD     I2C2_EV_IRQHandler               ; 33
                DCD     I2C2_ER_IRQHandler               ; 34
                DCD     SPI1_IRQHandler                  ; 35
                DCD     SPI2_IRQHandler                  ; 36
                DCD     USART1_IRQHandler                ; 37  <- ESP32 link
                DCD     USART2_IRQHandler                ; 38
                DCD     USART3_IRQHandler                ; 39  <- debug port
                DCD     EXTI15_10_IRQHandler             ; 40
                DCD     RTCAlarm_IRQHandler              ; 41
                DCD     USBWakeUp_IRQHandler             ; 42

__Vectors_End

__Vectors_Size  EQU     __Vectors_End - __Vectors


                AREA    |.text|, CODE, READONLY

; ------------------------------------------------------------------------------
; Reset entry
; ------------------------------------------------------------------------------
Reset_Handler   PROC
                EXPORT  Reset_Handler                    [WEAK]
                IMPORT  __main
                IMPORT  SystemInit                       [WEAK]
                LDR     R0, =SystemInit
                CMP     R0, #0
                BEQ     Reset_NoSystemInit
                BLX     R0                               ; run SystemInit if linked
Reset_NoSystemInit
                LDR     R0, =__main
                BX      R0                               ; C library init -> main
                ENDP


; ------------------------------------------------------------------------------
; Every unimplemented interrupt lands here and spins.
; A debugger will show PC pointing at whichever line was hit.
; ------------------------------------------------------------------------------
Default_Handler PROC
                EXPORT  NMI_Handler                      [WEAK]
                EXPORT  HardFault_Handler                [WEAK]
                EXPORT  MemManage_Handler                [WEAK]
                EXPORT  BusFault_Handler                 [WEAK]
                EXPORT  UsageFault_Handler               [WEAK]
                EXPORT  SVC_Handler                      [WEAK]
                EXPORT  DebugMon_Handler                 [WEAK]
                EXPORT  PendSV_Handler                   [WEAK]
                EXPORT  SysTick_Handler                  [WEAK]
                EXPORT  WWDG_IRQHandler                  [WEAK]
                EXPORT  PVD_IRQHandler                   [WEAK]
                EXPORT  TAMPER_IRQHandler                [WEAK]
                EXPORT  RTC_IRQHandler                   [WEAK]
                EXPORT  FLASH_IRQHandler                 [WEAK]
                EXPORT  RCC_IRQHandler                   [WEAK]
                EXPORT  EXTI0_IRQHandler                 [WEAK]
                EXPORT  EXTI1_IRQHandler                 [WEAK]
                EXPORT  EXTI2_IRQHandler                 [WEAK]
                EXPORT  EXTI3_IRQHandler                 [WEAK]
                EXPORT  EXTI4_IRQHandler                 [WEAK]
                EXPORT  DMA1_Channel1_IRQHandler         [WEAK]
                EXPORT  DMA1_Channel2_IRQHandler         [WEAK]
                EXPORT  DMA1_Channel3_IRQHandler         [WEAK]
                EXPORT  DMA1_Channel4_IRQHandler         [WEAK]
                EXPORT  DMA1_Channel5_IRQHandler         [WEAK]
                EXPORT  DMA1_Channel6_IRQHandler         [WEAK]
                EXPORT  DMA1_Channel7_IRQHandler         [WEAK]
                EXPORT  ADC1_2_IRQHandler                [WEAK]
                EXPORT  USB_HP_CAN1_TX_IRQHandler        [WEAK]
                EXPORT  USB_LP_CAN1_RX0_IRQHandler       [WEAK]
                EXPORT  CAN1_RX1_IRQHandler              [WEAK]
                EXPORT  CAN1_SCE_IRQHandler              [WEAK]
                EXPORT  EXTI9_5_IRQHandler               [WEAK]
                EXPORT  TIM1_BRK_IRQHandler              [WEAK]
                EXPORT  TIM1_UP_IRQHandler               [WEAK]
                EXPORT  TIM1_TRG_COM_IRQHandler          [WEAK]
                EXPORT  TIM1_CC_IRQHandler               [WEAK]
                EXPORT  TIM2_IRQHandler                  [WEAK]
                EXPORT  TIM3_IRQHandler                  [WEAK]
                EXPORT  TIM4_IRQHandler                  [WEAK]
                EXPORT  I2C1_EV_IRQHandler               [WEAK]
                EXPORT  I2C1_ER_IRQHandler               [WEAK]
                EXPORT  I2C2_EV_IRQHandler               [WEAK]
                EXPORT  I2C2_ER_IRQHandler               [WEAK]
                EXPORT  SPI1_IRQHandler                  [WEAK]
                EXPORT  SPI2_IRQHandler                  [WEAK]
                EXPORT  USART1_IRQHandler                [WEAK]
                EXPORT  USART2_IRQHandler                [WEAK]
                EXPORT  USART3_IRQHandler                [WEAK]
                EXPORT  EXTI15_10_IRQHandler             [WEAK]
                EXPORT  RTCAlarm_IRQHandler              [WEAK]
                EXPORT  USBWakeUp_IRQHandler             [WEAK]

NMI_Handler                     B       .
HardFault_Handler               B       .
MemManage_Handler               B       .
BusFault_Handler                B       .
UsageFault_Handler              B       .
SVC_Handler                     B       .
DebugMon_Handler                B       .
PendSV_Handler                  B       .
SysTick_Handler                 B       .
WWDG_IRQHandler                 B       .
PVD_IRQHandler                  B       .
TAMPER_IRQHandler               B       .
RTC_IRQHandler                  B       .
FLASH_IRQHandler                B       .
RCC_IRQHandler                  B       .
EXTI0_IRQHandler                B       .
EXTI1_IRQHandler                B       .
EXTI2_IRQHandler                B       .
EXTI3_IRQHandler                B       .
EXTI4_IRQHandler                B       .
DMA1_Channel1_IRQHandler        B       .
DMA1_Channel2_IRQHandler        B       .
DMA1_Channel3_IRQHandler        B       .
DMA1_Channel4_IRQHandler        B       .
DMA1_Channel5_IRQHandler        B       .
DMA1_Channel6_IRQHandler        B       .
DMA1_Channel7_IRQHandler        B       .
ADC1_2_IRQHandler               B       .
USB_HP_CAN1_TX_IRQHandler       B       .
USB_LP_CAN1_RX0_IRQHandler      B       .
CAN1_RX1_IRQHandler             B       .
CAN1_SCE_IRQHandler             B       .
EXTI9_5_IRQHandler              B       .
TIM1_BRK_IRQHandler             B       .
TIM1_UP_IRQHandler              B       .
TIM1_TRG_COM_IRQHandler         B       .
TIM1_CC_IRQHandler              B       .
TIM2_IRQHandler                 B       .
TIM3_IRQHandler                 B       .
TIM4_IRQHandler                 B       .
I2C1_EV_IRQHandler              B       .
I2C1_ER_IRQHandler              B       .
I2C2_EV_IRQHandler              B       .
I2C2_ER_IRQHandler              B       .
SPI1_IRQHandler                 B       .
SPI2_IRQHandler                 B       .
USART1_IRQHandler               B       .
USART2_IRQHandler               B       .
USART3_IRQHandler               B       .
EXTI15_10_IRQHandler            B       .
RTCAlarm_IRQHandler             B       .
USBWakeUp_IRQHandler            B       .
                ENDP

                ALIGN


; ------------------------------------------------------------------------------
; Stack / heap initialisation (standard library and microlib paths)
; ------------------------------------------------------------------------------
                IF      :DEF:__MICROLIB

                EXPORT  __initial_sp
                EXPORT  __heap_base
                EXPORT  __heap_limit

                ELSE

                IMPORT  __use_two_region_memory
                EXPORT  __user_initial_stackheap

__user_initial_stackheap
                LDR     R0, =  Heap_Mem
                LDR     R1, =(Stack_Mem + Stack_Size)
                LDR     R2, = (Heap_Mem +  Heap_Size)
                LDR     R3, = Stack_Mem
                BX      LR

                ALIGN

                ENDIF

                END
