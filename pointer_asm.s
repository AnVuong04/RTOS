;AnMinh Vuong
;9/26/25

	.def getMSP
    .def getPSP
    .def usePSP
    .def setPSP
    .def setPrivilege
    .def clearPrivilege
    .def getStackUsed
    .def getCONTROL
    .def myPop
    .def myPush
    .def setTMPL
    .def excReturn
    .def svc_ipcs
    .def svc_ps
    .def start
    .def svcRestartThread

.thumb
.text

getMSP:
    MRS R0, MSP     ; MSP to R0
    BX LR

getPSP:
    MRS R0, PSP     ; PSP to R0
    BX LR

usePSP:
    MRS R0, CONTROL ; save CONTROL
    ORR R0, #2      ; bit 1 set
    MSR CONTROL, R0 ; set CONTROL with new bit
    ISB             ; Instruction barrier
    BX LR

setPSP:
    MSR PSP, R0     ; move address to PSP
    ISB             ; Instruction barrier
    BX LR

setPrivilege:
    MRS R0, CONTROL ; save CONTROL
    ORR R0, #1      ; bit 0 set
    MSR CONTROL, R0 ; set CONTROL with modified bit
    ISB             ; Instruction barrier
    BX LR

clearPrivilege:
    MRS R0, CONTROL ; save CONTROL
    BIC R0, #1      ; clear bit 0
    MSR CONTROL, R0 ; set CONTROL
    ISB				; Instruction barrier
    BX LR

getStackUsed:
    MOV R0, LR		; EXC_RETURN to R0
    TST R0, #4  	; test bit 2
    ITE EQ
    MOVEQ R0, #1    ; bit2 = 0 = MSP
    MOVNE R0, #0    ; bit2 = 1 = PSP
    BX LR

getCONTROL:
    MRS R0, CONTROL
    BX LR

myPop:
    ;MRS R0, PSP	; PSP to R0
    ;ADD R0, R0, #4
    ;LDR R11, [R0], #4
    ;LDR R10, [R0], #4
    ;LDR R9, [R0], #4
    ;LDR R8, [R0], #4
    ;LDR R7, [R0], #4
    ;LDR R6, [R0], #4
    ;LDR R5, [R0], #4
    ;LDR R4, [R0], #4
    ;MSR PSP, R0	; update PSP with new addr
    ;BX LR
    MRS R0, PSP         ; PSP to R0
    LDR R11, [R0, #4]   ; load R11 (skip LR at offset 0)
    LDR R10, [R0, #8]
    LDR R9, [R0, #12]
    LDR R8, [R0, #16]
    LDR R7, [R0, #20]
    LDR R6, [R0, #24]
    LDR R5, [R0, #28]
    LDR R4, [R0, #32]
    ADD R0, R0, #36     ; move PSP past software regs (9 words: LR + R4-R11)
    MSR PSP, R0
    BX LR

myPush:
	MRS R0, PSP	; PSP to R0
    STR R4, [R0, #-4]!
    STR R5, [R0, #-4]!
    STR R6, [R0, #-4]!
    STR R7, [R0, #-4]!
    STR R8, [R0, #-4]!
    STR R9, [R0, #-4]!
    STR R10, [R0, #-4]!
    STR R11, [R0, #-4]!
    MOVW R1, #0xFFFD	; lower 16 bits
    MOVT R1, #0xFFFF	; upper 16 bits
    STR R1, [R0, #-4]!	; all 32 bits as LR
    MSR PSP, R0	; update PSP with new addr
    BX LR

setTMPL:
    MRS R0, CONTROL ; CONTROL reg
    ORR R0, #1      ; TMPL bit 0
    MSR CONTROL, R0 ; modified bit
    ISB             ; Instruction barrier
    BX LR

excReturn:
	MOVW LR, #0xFFFD    ; lower 16 bits
    MOVT LR, #0xFFFF    ; upper 16 bits
    BX LR

start:
    MRS R1, CONTROL
    ORR R1, R1, #1      ; nPRIV = 1 (unprivileged)
    MSR CONTROL, R1
    ISB
    BX  R0

; FOR STRUCT
svc_ipcs:
    SVC #14
    BX  LR

svc_ps:
    SVC #16
    BX  LR

svcRestartThread:
    SVC #17
    BX  LR
