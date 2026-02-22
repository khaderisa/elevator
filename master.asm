;=============================================================================
;  MASTER PIC16F877A - Non-Blocking Multi-Elevator + UART + Floor Calls
;
;  Hospital Elevator System:
;    Elev1 & Elev2 = Patients & Visitors
;    Elev3 = Hospital Personnel
;
;  UART: Sends elevator status to 3 slave PICs (one per floor)
;    TX on RC6 (pin 25), 9600 baud @ 4MHz
;
;  Floor Call Inputs (from slave PICs, 3 wires each):
;  ????????????????????????????????????
;    RA0 (pin2): Floor 0 data bit 0    RE0 (pin8):  Floor 0 Enable
;    RA1 (pin3): Floor 0 data bit 1
;    RA2 (pin4): Floor 1 data bit 0    RE1 (pin9):  Floor 1 Enable
;    RA3 (pin5): Floor 1 data bit 1
;    RA4 (pin6): Floor 2 data bit 0    RE2 (pin10): Floor 2 Enable
;    RA5 (pin7): Floor 2 data bit 1
;
;    Data encoding: 00=PV_UP, 01=PV_DN, 10=HP_UP, 11=HP_DN
;
;  Motor/Button/Sensor Pins:
;  ????????????????????????????????????
;    RB0-RB2: Elevator 1 motor (74HC138 #1)
;    RB3-RB5: Elevator 2 motor (74HC138 #2)
;    RB6-RB7+RC0: Elevator 3 motor (74HC138 #3)
;    RC1-RC4: MUX selection (S0-S3)
;    RC5:     Elev1 Btn A0 (input)
;    RC6:     UART TX (output)
;    RC7:     Elev1 Btn A1 (input)
;    RD0:     Elev1 Btn A2 (input)
;    RD1-RD3: Elev2 Buttons (input)
;    RD4-RD6: Elev3 Buttons (input)
;    RD7:     MUX output (input)
;
;  UART Protocol (Master ? Slave):
;  ????????????????????????????????????
;    Sends 4 bytes per update:
;      Byte 0: 0xAA (sync/header)
;      Byte 1: Elev1 data [state:4 | floor:4]
;      Byte 2: Elev2 data [state:4 | floor:4]
;      Byte 3: Elev3 data [state:4 | floor:4]
;
;    State nibble (high):          Floor nibble (low):
;      0 = Idle                      0 = Floor 0
;      1 = Moving Up                 1 = Floor 1
;      2 = Moving Down               2 = Floor 2
;      3 = Arrived
;      4 = Buzzer
;      5 = Door Opening
;      6 = Door Open
;      7 = Door Closing
;
;  Sensor Mapping to MUX Inputs:
;  ????????????????????????????????????
;    I0-I2:   Door Closed (Elev 1,2,3)
;    I3-I5:   Door Open (Elev 1,2,3)
;    I6-I8:   IR Obstacle (Elev 1,2,3)
;    I9-I11:  Floor Position (Elev 1,2,3)
;    I12-I14: Overweight (Elev 1,2,3)
;    I15:     GND (unused)
;
;=============================================================================

    LIST        P=16F877A
    #include    <P16F877A.INC>

    __CONFIG    _FOSC_XT & _WDTE_OFF & _PWRTE_ON & _BOREN_ON & _LVP_OFF & _CPD_OFF & _WRT_OFF & _CP_OFF

;-----------------------------------------------------------------------------
; CONSTANTS
;-----------------------------------------------------------------------------
#define CMD_IDLE        D'0'
#define CMD_MOTOR_UP    D'1'
#define CMD_MOTOR_DOWN  D'2'
#define CMD_DOOR_OPEN   D'3'
#define CMD_DOOR_CLOSE  D'4'
#define CMD_BUZZER      D'5'

#define ENC_FLOOR_0     D'6'
#define ENC_FLOOR_1     D'5'
#define ENC_FLOOR_2     D'4'
#define ENC_DOOR_OPEN   D'3'
#define ENC_DOOR_CLOSE  D'2'
#define ENC_NONE        D'7'

; States
#define ST_IDLE             D'0'
#define ST_MOVING_UP        D'1'
#define ST_MOVING_DOWN      D'2'
#define ST_ARRIVED          D'3'
#define ST_BUZZER           D'4'
#define ST_DOOR_OPENING     D'5'
#define ST_DOOR_OPEN_WAIT   D'6'
#define ST_DOOR_CLOSING     D'7'

; UART
#define UART_SYNC       0xAA        ; Sync byte header
#define UART_BAUD_VAL   D'25'       ; 9600 baud @ 4MHz: SPBRG=25

; Timer values
; Measured: main loop takes ~20ms per iteration (MUX scan + UART)
; Using TIMER_L only (H=0), count = time_ms / 20ms
; 3 sec = 150 counts, 2 sec = 100, 1 sec = 50
;
; We set H=0 and L=count in the SET_TIMER macro sections
; H is kept for compatibility but set to 0
#define TIMER_FLOOR_VAL D'150'      ; ~3 sec floor travel
#define TIMER_DOOR_VAL  D'100'      ; ~2 sec door
#define TIMER_BUZZ_VAL  D'50'       ; ~1 sec buzzer
#define TIMER_WAIT_VAL  D'150'      ; ~3 sec door open wait
#define TIMER_UART_VAL  D'8'        ; ~150ms between UART sends

; MUX channels
#define MUX_DOOR1_CLOSED    D'0'
#define MUX_DOOR2_CLOSED    D'1'
#define MUX_DOOR3_CLOSED    D'2'
#define MUX_DOOR1_OPEN      D'3'
#define MUX_DOOR2_OPEN      D'4'
#define MUX_DOOR3_OPEN      D'5'
#define MUX_IR1_OBSTACLE    D'6'
#define MUX_IR2_OBSTACLE    D'7'
#define MUX_IR3_OBSTACLE    D'8'
#define MUX_FLOOR1_POS      D'9'
#define MUX_FLOOR2_POS      D'10'
#define MUX_FLOOR3_POS      D'11'
#define MUX_OVERWEIGHT1     D'12'
#define MUX_OVERWEIGHT2     D'13'
#define MUX_OVERWEIGHT3     D'14'

;-----------------------------------------------------------------------------
; VARIABLES
;-----------------------------------------------------------------------------
    CBLOCK  0x20
        ELEV1_CURRENT:1
        ELEV2_CURRENT:1
        ELEV3_CURRENT:1
        
        ELEV1_TARGET:1
        ELEV2_TARGET:1
        ELEV3_TARGET:1
        
        ELEV1_STATE:1
        ELEV2_STATE:1
        ELEV3_STATE:1
        
        ; Non-blocking timers
        ELEV1_TIMER_H:1
        ELEV1_TIMER_L:1
        ELEV2_TIMER_H:1
        ELEV2_TIMER_L:1
        ELEV3_TIMER_H:1
        ELEV3_TIMER_L:1
        
        ; UART send timer
        UART_TIMER_H:1
        UART_TIMER_L:1
        
        ; Button readings
        ELEV1_BUTTONS:1
        ELEV2_BUTTONS:1
        ELEV3_BUTTONS:1
        
        ELEV1_BTN_PREV:1
        ELEV2_BTN_PREV:1
        ELEV3_BTN_PREV:1
        
        DELAY_COUNT1:1
        
        TEMP:1
        TEMP2:1
        MOTOR_CMD:1
        UART_BYTE:1             ; Byte to transmit
        
        ; Sensors
        SENSOR_DOOR1_CLOSED:1
        SENSOR_DOOR2_CLOSED:1
        SENSOR_DOOR3_CLOSED:1
        SENSOR_DOOR1_OPEN:1
        SENSOR_DOOR2_OPEN:1
        SENSOR_DOOR3_OPEN:1
        SENSOR_IR1_OBSTACLE:1
        SENSOR_IR2_OBSTACLE:1
        SENSOR_IR3_OBSTACLE:1
        SENSOR_FLOOR1_POS:1
        SENSOR_FLOOR2_POS:1
        SENSOR_FLOOR3_POS:1
        SENSOR_OVERWEIGHT1:1
        SENSOR_OVERWEIGHT2:1
        SENSOR_OVERWEIGHT3:1
        
        MUX_CHANNEL:1
        MUX_TEMP:1
        
        ; Floor call system (from slave PICs)
        FLOOR_CALL_DATA:1       ; 2-bit data read from slave
        FLOOR_CALL_FLOOR:1      ; Which floor called (0,1,2)
        FLOOR_EN_PREV:1         ; Previous enable states (bits 0,1,2)
        FLOOR_EN_CURRENT:1      ; Current enable states
        
        ; Elevator distance calc
        ELEV1_DIST:1
        ELEV2_DIST:1
    ENDC

;=============================================================================
; RESET & INTERRUPT VECTORS
;=============================================================================
    ORG     0x0000
    GOTO    MAIN

    ORG     0x0004
    RETFIE

;=============================================================================
; MAIN PROGRAM
;=============================================================================
MAIN:
    CALL    INIT_PORTS
    CALL    INIT_UART
    CALL    INIT_VARS
    
MAIN_LOOP:
    CALL    READ_ALL_MUX_SENSORS
    
    CALL    READ_ELEV1_BUTTONS
    CALL    READ_ELEV2_BUTTONS
    CALL    READ_ELEV3_BUTTONS
    
    CALL    PROCESS_ELEV1_BUTTONS
    CALL    PROCESS_ELEV2_BUTTONS
    CALL    PROCESS_ELEV3_BUTTONS
    
    ; Read floor call buttons from slave PICs
    CALL    READ_FLOOR_CALLS
    
    CALL    UPDATE_ELEV1
    CALL    UPDATE_ELEV2
    CALL    UPDATE_ELEV3
    
    ; Send status to slave via UART (throttled by timer)
    CALL    UART_SEND_STATUS
    
    CALL    DELAY_1MS
    GOTO    MAIN_LOOP

;=============================================================================
; INITIALIZE PORTS
;=============================================================================
INIT_PORTS:
    BSF     STATUS, RP0
    
    MOVLW   0x07
    MOVWF   ADCON1              ; All pins digital (incl RE0-RE2)
    
    CLRF    TRISB               ; PORTB all outputs (motors)
    
    ; PORTC:
    ;   RC0: Output (Elev3 motor bit2)
    ;   RC1-RC4: Output (MUX select S0-S3)
    ;   RC5: Input (Elev1 Btn A0)
    ;   RC6: Output (UART TX) ? configured by UART init
    ;   RC7: Input (Elev1 Btn A1)
    MOVLW   B'10100000'         ; RC5=in, RC7=in, rest=out
    MOVWF   TRISC
    
    ; PORTD:
    ;   RD0: Input (Elev1 Btn A2)
    ;   RD1: Input (Elev2 Btn A0)
    ;   RD2: Input (Elev2 Btn A1)
    ;   RD3: Input (Elev2 Btn A2)
    ;   RD4: Input (Elev3 Btn A0)
    ;   RD5: Input (Elev3 Btn A1)
    ;   RD6: Input (Elev3 Btn A2)
    ;   RD7: Input (MUX output)
    MOVLW   B'11111111'         ; All inputs
    MOVWF   TRISD
    
    ; PORTA: All inputs (floor call data from slaves)
    ;   RA0: Floor 0 data bit 0 (input)
    ;   RA1: Floor 0 data bit 1 (input)
    ;   RA2: Floor 1 data bit 0 (input)
    ;   RA3: Floor 1 data bit 1 (input)
    ;   RA4: Floor 2 data bit 0 (input)
    ;   RA5: Floor 2 data bit 1 (input)
    MOVLW   0x3F
    MOVWF   TRISA               ; PORTA all inputs
    
    ; PORTE: All inputs (floor call enables from slaves)
    ;   RE0: Floor 0 Enable (input)
    ;   RE1: Floor 1 Enable (input)
    ;   RE2: Floor 2 Enable (input)
    MOVLW   0x07
    MOVWF   TRISE               ; PORTE all inputs
    
    BCF     STATUS, RP0
    
    CLRF    PORTA
    CLRF    PORTB
    CLRF    PORTC
    CLRF    PORTD
    CLRF    PORTE
    
    RETURN

;=============================================================================
; INITIALIZE UART - 9600 baud @ 4MHz
;=============================================================================
INIT_UART:
    BSF     STATUS, RP0         ; Bank 1
    
    ; Set baud rate: 9600 @ 4MHz ? SPBRG = 25
    MOVLW   UART_BAUD_VAL
    MOVWF   SPBRG
    
    ; TXSTA: Enable transmit, async mode, high speed
    MOVLW   B'00100100'         ; TXEN=1, BRGH=1, SYNC=0
    MOVWF   TXSTA
    
    BCF     STATUS, RP0         ; Bank 0
    
    ; RCSTA: Enable serial port
    MOVLW   B'10000000'         ; SPEN=1 (enables RC6 as TX)
    MOVWF   RCSTA
    
    RETURN

;=============================================================================
; INITIALIZE VARIABLES
;=============================================================================
INIT_VARS:
    CLRF    ELEV1_CURRENT
    CLRF    ELEV2_CURRENT
    CLRF    ELEV3_CURRENT
    
    CLRF    ELEV1_TARGET
    CLRF    ELEV2_TARGET
    CLRF    ELEV3_TARGET
    
    CLRF    ELEV1_STATE
    CLRF    ELEV2_STATE
    CLRF    ELEV3_STATE
    
    CLRF    ELEV1_TIMER_H
    CLRF    ELEV1_TIMER_L
    CLRF    ELEV2_TIMER_H
    CLRF    ELEV2_TIMER_L
    CLRF    ELEV3_TIMER_H
    CLRF    ELEV3_TIMER_L
    
    ; UART timer - send immediately first time
    CLRF    UART_TIMER_H
    CLRF    UART_TIMER_L
    
    MOVLW   ENC_NONE
    MOVWF   ELEV1_BUTTONS
    MOVWF   ELEV2_BUTTONS
    MOVWF   ELEV3_BUTTONS
    MOVWF   ELEV1_BTN_PREV
    MOVWF   ELEV2_BTN_PREV
    MOVWF   ELEV3_BTN_PREV
    
    CLRF    SENSOR_DOOR1_CLOSED
    CLRF    SENSOR_DOOR2_CLOSED
    CLRF    SENSOR_DOOR3_CLOSED
    CLRF    SENSOR_DOOR1_OPEN
    CLRF    SENSOR_DOOR2_OPEN
    CLRF    SENSOR_DOOR3_OPEN
    CLRF    SENSOR_IR1_OBSTACLE
    CLRF    SENSOR_IR2_OBSTACLE
    CLRF    SENSOR_IR3_OBSTACLE
    CLRF    SENSOR_FLOOR1_POS
    CLRF    SENSOR_FLOOR2_POS
    CLRF    SENSOR_FLOOR3_POS
    CLRF    SENSOR_OVERWEIGHT1
    CLRF    SENSOR_OVERWEIGHT2
    CLRF    SENSOR_OVERWEIGHT3
    
    CLRF    MUX_CHANNEL
    
    CLRF    FLOOR_CALL_DATA
    CLRF    FLOOR_CALL_FLOOR
    CLRF    FLOOR_EN_PREV
    CLRF    FLOOR_EN_CURRENT
    CLRF    ELEV1_DIST
    CLRF    ELEV2_DIST
    
    CALL    ELEV1_MOTOR_IDLE
    CALL    ELEV2_MOTOR_IDLE
    CALL    ELEV3_MOTOR_IDLE
    
    RETURN

;=============================================================================
; UART TRANSMIT FUNCTIONS
;=============================================================================

;-----------------------------------------------------------------------------
; UART_SEND_BYTE - Send one byte via UART
; Input: UART_BYTE = byte to send
;-----------------------------------------------------------------------------
UART_SEND_BYTE:
    BSF     STATUS, RP0         ; Bank 1
UART_WAIT_TX:
    BTFSS   TXSTA, TRMT         ; Wait until TSR is empty
    GOTO    UART_WAIT_TX
    BCF     STATUS, RP0         ; Bank 0
    MOVF    UART_BYTE, W
    MOVWF   TXREG               ; Load byte into transmit register
    RETURN

;-----------------------------------------------------------------------------
; UART_SEND_STATUS - Send all 3 elevator states to slave
; Throttled: only sends every ~300ms (TIMER_UART_VAL)
; Protocol: [0xAA] [Elev1: state<<4 | floor] [Elev2] [Elev3]
;-----------------------------------------------------------------------------
UART_SEND_STATUS:
    ; Check UART timer
    MOVF    UART_TIMER_H, F
    BTFSS   STATUS, Z
    GOTO    UART_DEC_TIMER
    MOVF    UART_TIMER_L, F
    BTFSS   STATUS, Z
    GOTO    UART_DEC_TIMER_L
    
    ; Timer expired - send data
    ; Byte 0: Sync header 0xAA
    MOVLW   UART_SYNC
    MOVWF   UART_BYTE
    CALL    UART_SEND_BYTE
    
    ; Byte 1: Elevator 1 [state:4 | floor:4]
    SWAPF   ELEV1_STATE, W      ; State to high nibble
    ANDLW   0xF0
    MOVWF   TEMP
    MOVF    ELEV1_CURRENT, W
    ANDLW   0x0F
    IORWF   TEMP, W
    MOVWF   UART_BYTE
    CALL    UART_SEND_BYTE
    
    ; Byte 2: Elevator 2
    SWAPF   ELEV2_STATE, W
    ANDLW   0xF0
    MOVWF   TEMP
    MOVF    ELEV2_CURRENT, W
    ANDLW   0x0F
    IORWF   TEMP, W
    MOVWF   UART_BYTE
    CALL    UART_SEND_BYTE
    
    ; Byte 3: Elevator 3
    SWAPF   ELEV3_STATE, W
    ANDLW   0xF0
    MOVWF   TEMP
    MOVF    ELEV3_CURRENT, W
    ANDLW   0x0F
    IORWF   TEMP, W
    MOVWF   UART_BYTE
    CALL    UART_SEND_BYTE
    
    ; Reset UART timer
    CLRF    UART_TIMER_H
    MOVLW   TIMER_UART_VAL
    MOVWF   UART_TIMER_L
    RETURN

UART_DEC_TIMER:
    MOVF    UART_TIMER_L, F
    BTFSS   STATUS, Z
    GOTO    UART_DEC_TIMER_L
    DECF    UART_TIMER_H, F
    MOVLW   D'255'
    MOVWF   UART_TIMER_L
    RETURN
UART_DEC_TIMER_L:
    DECF    UART_TIMER_L, F
    RETURN

;=============================================================================
; MUX SENSOR READING - Output on RD7 (pin 30)
;=============================================================================

READ_ALL_MUX_SENSORS:
    CLRF    MUX_CHANNEL
READ_MUX_LOOP:
    MOVF    MUX_CHANNEL, W
    SUBLW   D'14'
    BTFSS   STATUS, C
    GOTO    READ_MUX_DONE
    MOVF    MUX_CHANNEL, W
    CALL    SET_MUX_CHANNEL
    CALL    DELAY_MUX_SETTLE
    CALL    READ_MUX_OUTPUT
    CALL    STORE_SENSOR_VALUE
    INCF    MUX_CHANNEL, F
    GOTO    READ_MUX_LOOP
READ_MUX_DONE:
    RETURN

SET_MUX_CHANNEL:
    MOVWF   MUX_TEMP
    BCF     PORTC, 1
    BCF     PORTC, 2
    BCF     PORTC, 3
    BCF     PORTC, 4
    BTFSC   MUX_TEMP, 0
    BSF     PORTC, 1
    BTFSC   MUX_TEMP, 1
    BSF     PORTC, 2
    BTFSC   MUX_TEMP, 2
    BSF     PORTC, 3
    BTFSC   MUX_TEMP, 3
    BSF     PORTC, 4
    RETURN

READ_MUX_OUTPUT:
    CLRW
    BTFSC   PORTD, 7
    MOVLW   .1
    RETURN

STORE_SENSOR_VALUE:
    MOVWF   MUX_TEMP
    MOVF    MUX_CHANNEL, W
    ADDWF   PCL, F
    GOTO    STORE_CH0
    GOTO    STORE_CH1
    GOTO    STORE_CH2
    GOTO    STORE_CH3
    GOTO    STORE_CH4
    GOTO    STORE_CH5
    GOTO    STORE_CH6
    GOTO    STORE_CH7
    GOTO    STORE_CH8
    GOTO    STORE_CH9
    GOTO    STORE_CH10
    GOTO    STORE_CH11
    GOTO    STORE_CH12
    GOTO    STORE_CH13
    GOTO    STORE_CH14

STORE_CH0:
    MOVF    MUX_TEMP, W
    MOVWF   SENSOR_DOOR1_CLOSED
    RETURN
STORE_CH1:
    MOVF    MUX_TEMP, W
    MOVWF   SENSOR_DOOR2_CLOSED
    RETURN
STORE_CH2:
    MOVF    MUX_TEMP, W
    MOVWF   SENSOR_DOOR3_CLOSED
    RETURN
STORE_CH3:
    MOVF    MUX_TEMP, W
    MOVWF   SENSOR_DOOR1_OPEN
    RETURN
STORE_CH4:
    MOVF    MUX_TEMP, W
    MOVWF   SENSOR_DOOR2_OPEN
    RETURN
STORE_CH5:
    MOVF    MUX_TEMP, W
    MOVWF   SENSOR_DOOR3_OPEN
    RETURN
STORE_CH6:
    MOVF    MUX_TEMP, W
    MOVWF   SENSOR_IR1_OBSTACLE
    RETURN
STORE_CH7:
    MOVF    MUX_TEMP, W
    MOVWF   SENSOR_IR2_OBSTACLE
    RETURN
STORE_CH8:
    MOVF    MUX_TEMP, W
    MOVWF   SENSOR_IR3_OBSTACLE
    RETURN
STORE_CH9:
    MOVF    MUX_TEMP, W
    MOVWF   SENSOR_FLOOR1_POS
    RETURN
STORE_CH10:
    MOVF    MUX_TEMP, W
    MOVWF   SENSOR_FLOOR2_POS
    RETURN
STORE_CH11:
    MOVF    MUX_TEMP, W
    MOVWF   SENSOR_FLOOR3_POS
    RETURN
STORE_CH12:
    MOVF    MUX_TEMP, W
    MOVWF   SENSOR_OVERWEIGHT1
    RETURN
STORE_CH13:
    MOVF    MUX_TEMP, W
    MOVWF   SENSOR_OVERWEIGHT2
    RETURN
STORE_CH14:
    MOVF    MUX_TEMP, W
    MOVWF   SENSOR_OVERWEIGHT3
    RETURN

DELAY_MUX_SETTLE:
    MOVLW   D'5'
    MOVWF   TEMP2
DELAY_MUX_LP:
    DECFSZ  TEMP2, F
    GOTO    DELAY_MUX_LP
    RETURN

;=============================================================================
; READ CABIN BUTTONS - NEW PIN MAPPING
;=============================================================================

; Elevator 1: RC5 (A0), RC7 (A1), RD0 (A2)
READ_ELEV1_BUTTONS:
    CLRF    TEMP
    BTFSC   PORTC, 5            ; A0 from RC5
    BSF     TEMP, 0
    BTFSC   PORTC, 7            ; A1 from RC7
    BSF     TEMP, 1
    BTFSC   PORTD, 0            ; A2 from RD0
    BSF     TEMP, 2
    MOVF    TEMP, W
    ANDLW   B'00000111'
    MOVWF   ELEV1_BUTTONS
    RETURN

; Elevator 2: RD1 (A0), RD2 (A1), RD3 (A2)
READ_ELEV2_BUTTONS:
    CLRF    TEMP
    BTFSC   PORTD, 1            ; A0 from RD1
    BSF     TEMP, 0
    BTFSC   PORTD, 2            ; A1 from RD2
    BSF     TEMP, 1
    BTFSC   PORTD, 3            ; A2 from RD3
    BSF     TEMP, 2
    MOVF    TEMP, W
    ANDLW   B'00000111'
    MOVWF   ELEV2_BUTTONS
    RETURN

; Elevator 3: RD4 (A0), RD5 (A1), RD6 (A2)
READ_ELEV3_BUTTONS:
    CLRF    TEMP
    BTFSC   PORTD, 4            ; A0 from RD4
    BSF     TEMP, 0
    BTFSC   PORTD, 5            ; A1 from RD5
    BSF     TEMP, 1
    BTFSC   PORTD, 6            ; A2 from RD6
    BSF     TEMP, 2
    MOVF    TEMP, W
    ANDLW   B'00000111'
    MOVWF   ELEV3_BUTTONS
    RETURN

;=============================================================================
; PROCESS BUTTONS (Edge Detection)
;=============================================================================

; --- Elevator 1 ---
PROCESS_ELEV1_BUTTONS:
    MOVF    ELEV1_BUTTONS, W
    SUBWF   ELEV1_BTN_PREV, W
    BTFSC   STATUS, Z
    RETURN
    MOVF    ELEV1_BUTTONS, W
    MOVWF   ELEV1_BTN_PREV
    
    MOVF    ELEV1_BUTTONS, W
    SUBLW   ENC_FLOOR_0
    BTFSC   STATUS, Z
    GOTO    E1_REQ_FLOOR_0
    MOVF    ELEV1_BUTTONS, W
    SUBLW   ENC_FLOOR_1
    BTFSC   STATUS, Z
    GOTO    E1_REQ_FLOOR_1
    MOVF    ELEV1_BUTTONS, W
    SUBLW   ENC_FLOOR_2
    BTFSC   STATUS, Z
    GOTO    E1_REQ_FLOOR_2
    MOVF    ELEV1_BUTTONS, W
    SUBLW   ENC_DOOR_OPEN
    BTFSC   STATUS, Z
    GOTO    E1_REQ_DOOR_OPEN
    MOVF    ELEV1_BUTTONS, W
    SUBLW   ENC_DOOR_CLOSE
    BTFSC   STATUS, Z
    GOTO    E1_REQ_DOOR_CLOSE
    RETURN

E1_REQ_FLOOR_0:
    MOVF    ELEV1_CURRENT, F
    BTFSC   STATUS, Z
    RETURN
    MOVF    ELEV1_STATE, W
    SUBLW   ST_IDLE
    BTFSS   STATUS, Z
    RETURN
    CLRF    ELEV1_TARGET
    GOTO    E1_START_MOVE

E1_REQ_FLOOR_1:
    MOVF    ELEV1_CURRENT, W
    SUBLW   .1
    BTFSC   STATUS, Z
    RETURN
    MOVF    ELEV1_STATE, W
    SUBLW   ST_IDLE
    BTFSS   STATUS, Z
    RETURN
    MOVLW   .1
    MOVWF   ELEV1_TARGET
    GOTO    E1_START_MOVE

E1_REQ_FLOOR_2:
    MOVF    ELEV1_CURRENT, W
    SUBLW   .2
    BTFSC   STATUS, Z
    RETURN
    MOVF    ELEV1_STATE, W
    SUBLW   ST_IDLE
    BTFSS   STATUS, Z
    RETURN
    MOVLW   .2
    MOVWF   ELEV1_TARGET
    GOTO    E1_START_MOVE

E1_START_MOVE:
    MOVF    ELEV1_CURRENT, W
    SUBWF   ELEV1_TARGET, W
    BTFSC   STATUS, C
    GOTO    E1_GO_UP
    GOTO    E1_GO_DOWN
E1_GO_UP:
    MOVLW   ST_MOVING_UP
    MOVWF   ELEV1_STATE
    MOVLW   CMD_MOTOR_UP
    MOVWF   MOTOR_CMD
    CALL    ELEV1_SET_MOTOR
    CLRF    ELEV1_TIMER_H
    MOVLW   TIMER_FLOOR_VAL
    MOVWF   ELEV1_TIMER_L
    RETURN
E1_GO_DOWN:
    MOVLW   ST_MOVING_DOWN
    MOVWF   ELEV1_STATE
    MOVLW   CMD_MOTOR_DOWN
    MOVWF   MOTOR_CMD
    CALL    ELEV1_SET_MOTOR
    CLRF    ELEV1_TIMER_H
    MOVLW   TIMER_FLOOR_VAL
    MOVWF   ELEV1_TIMER_L
    RETURN

E1_REQ_DOOR_OPEN:
    MOVF    ELEV1_STATE, W
    SUBLW   ST_IDLE
    BTFSS   STATUS, Z
    RETURN
    ; Safety: don't open door if not at a floor (floor sensor must be 1)
    MOVF    SENSOR_FLOOR1_POS, F
    BTFSC   STATUS, Z
    RETURN                          ; Floor sensor=0, not at floor!
    MOVLW   ST_DOOR_OPENING
    MOVWF   ELEV1_STATE
    MOVLW   CMD_DOOR_OPEN
    MOVWF   MOTOR_CMD
    CALL    ELEV1_SET_MOTOR
    CLRF    ELEV1_TIMER_H
    MOVLW   TIMER_DOOR_VAL
    MOVWF   ELEV1_TIMER_L
    RETURN

E1_REQ_DOOR_CLOSE:
    MOVF    ELEV1_STATE, W
    SUBLW   ST_DOOR_OPEN_WAIT
    BTFSS   STATUS, Z
    RETURN
    ; Safety: don't close if overweight
    MOVF    SENSOR_OVERWEIGHT1, F
    BTFSS   STATUS, Z
    RETURN                          ; Overweight! Stay open
    ; Safety: don't close if IR obstacle
    MOVF    SENSOR_IR1_OBSTACLE, F
    BTFSS   STATUS, Z
    RETURN                          ; Obstacle! Stay open
    MOVLW   ST_DOOR_CLOSING
    MOVWF   ELEV1_STATE
    MOVLW   CMD_DOOR_CLOSE
    MOVWF   MOTOR_CMD
    CALL    ELEV1_SET_MOTOR
    CLRF    ELEV1_TIMER_H
    MOVLW   TIMER_DOOR_VAL
    MOVWF   ELEV1_TIMER_L
    RETURN

; --- Elevator 2 ---
PROCESS_ELEV2_BUTTONS:
    MOVF    ELEV2_BUTTONS, W
    SUBWF   ELEV2_BTN_PREV, W
    BTFSC   STATUS, Z
    RETURN
    MOVF    ELEV2_BUTTONS, W
    MOVWF   ELEV2_BTN_PREV
    
    MOVF    ELEV2_BUTTONS, W
    SUBLW   ENC_FLOOR_0
    BTFSC   STATUS, Z
    GOTO    E2_REQ_FLOOR_0
    MOVF    ELEV2_BUTTONS, W
    SUBLW   ENC_FLOOR_1
    BTFSC   STATUS, Z
    GOTO    E2_REQ_FLOOR_1
    MOVF    ELEV2_BUTTONS, W
    SUBLW   ENC_FLOOR_2
    BTFSC   STATUS, Z
    GOTO    E2_REQ_FLOOR_2
    MOVF    ELEV2_BUTTONS, W
    SUBLW   ENC_DOOR_OPEN
    BTFSC   STATUS, Z
    GOTO    E2_REQ_DOOR_OPEN
    MOVF    ELEV2_BUTTONS, W
    SUBLW   ENC_DOOR_CLOSE
    BTFSC   STATUS, Z
    GOTO    E2_REQ_DOOR_CLOSE
    RETURN

E2_REQ_FLOOR_0:
    MOVF    ELEV2_CURRENT, F
    BTFSC   STATUS, Z
    RETURN
    MOVF    ELEV2_STATE, W
    SUBLW   ST_IDLE
    BTFSS   STATUS, Z
    RETURN
    CLRF    ELEV2_TARGET
    GOTO    E2_START_MOVE
E2_REQ_FLOOR_1:
    MOVF    ELEV2_CURRENT, W
    SUBLW   .1
    BTFSC   STATUS, Z
    RETURN
    MOVF    ELEV2_STATE, W
    SUBLW   ST_IDLE
    BTFSS   STATUS, Z
    RETURN
    MOVLW   .1
    MOVWF   ELEV2_TARGET
    GOTO    E2_START_MOVE
E2_REQ_FLOOR_2:
    MOVF    ELEV2_CURRENT, W
    SUBLW   .2
    BTFSC   STATUS, Z
    RETURN
    MOVF    ELEV2_STATE, W
    SUBLW   ST_IDLE
    BTFSS   STATUS, Z
    RETURN
    MOVLW   .2
    MOVWF   ELEV2_TARGET
    GOTO    E2_START_MOVE

E2_START_MOVE:
    MOVF    ELEV2_CURRENT, W
    SUBWF   ELEV2_TARGET, W
    BTFSC   STATUS, C
    GOTO    E2_GO_UP
    GOTO    E2_GO_DOWN
E2_GO_UP:
    MOVLW   ST_MOVING_UP
    MOVWF   ELEV2_STATE
    MOVLW   CMD_MOTOR_UP
    MOVWF   MOTOR_CMD
    CALL    ELEV2_SET_MOTOR
    CLRF    ELEV2_TIMER_H
    MOVLW   TIMER_FLOOR_VAL
    MOVWF   ELEV2_TIMER_L
    RETURN
E2_GO_DOWN:
    MOVLW   ST_MOVING_DOWN
    MOVWF   ELEV2_STATE
    MOVLW   CMD_MOTOR_DOWN
    MOVWF   MOTOR_CMD
    CALL    ELEV2_SET_MOTOR
    CLRF    ELEV2_TIMER_H
    MOVLW   TIMER_FLOOR_VAL
    MOVWF   ELEV2_TIMER_L
    RETURN

E2_REQ_DOOR_OPEN:
    MOVF    ELEV2_STATE, W
    SUBLW   ST_IDLE
    BTFSS   STATUS, Z
    RETURN
    ; Safety: don't open door if not at a floor
    MOVF    SENSOR_FLOOR2_POS, F
    BTFSC   STATUS, Z
    RETURN                          ; Floor sensor=0, not at floor!
    MOVLW   ST_DOOR_OPENING
    MOVWF   ELEV2_STATE
    MOVLW   CMD_DOOR_OPEN
    MOVWF   MOTOR_CMD
    CALL    ELEV2_SET_MOTOR
    CLRF    ELEV2_TIMER_H
    MOVLW   TIMER_DOOR_VAL
    MOVWF   ELEV2_TIMER_L
    RETURN
E2_REQ_DOOR_CLOSE:
    MOVF    ELEV2_STATE, W
    SUBLW   ST_DOOR_OPEN_WAIT
    BTFSS   STATUS, Z
    RETURN
    ; Safety: don't close if overweight
    MOVF    SENSOR_OVERWEIGHT2, F
    BTFSS   STATUS, Z
    RETURN
    ; Safety: don't close if IR obstacle
    MOVF    SENSOR_IR2_OBSTACLE, F
    BTFSS   STATUS, Z
    RETURN
    MOVLW   ST_DOOR_CLOSING
    MOVWF   ELEV2_STATE
    MOVLW   CMD_DOOR_CLOSE
    MOVWF   MOTOR_CMD
    CALL    ELEV2_SET_MOTOR
    CLRF    ELEV2_TIMER_H
    MOVLW   TIMER_DOOR_VAL
    MOVWF   ELEV2_TIMER_L
    RETURN

; --- Elevator 3 ---
PROCESS_ELEV3_BUTTONS:
    MOVF    ELEV3_BUTTONS, W
    SUBWF   ELEV3_BTN_PREV, W
    BTFSC   STATUS, Z
    RETURN
    MOVF    ELEV3_BUTTONS, W
    MOVWF   ELEV3_BTN_PREV
    
    MOVF    ELEV3_BUTTONS, W
    SUBLW   ENC_FLOOR_0
    BTFSC   STATUS, Z
    GOTO    E3_REQ_FLOOR_0
    MOVF    ELEV3_BUTTONS, W
    SUBLW   ENC_FLOOR_1
    BTFSC   STATUS, Z
    GOTO    E3_REQ_FLOOR_1
    MOVF    ELEV3_BUTTONS, W
    SUBLW   ENC_FLOOR_2
    BTFSC   STATUS, Z
    GOTO    E3_REQ_FLOOR_2
    MOVF    ELEV3_BUTTONS, W
    SUBLW   ENC_DOOR_OPEN
    BTFSC   STATUS, Z
    GOTO    E3_REQ_DOOR_OPEN
    MOVF    ELEV3_BUTTONS, W
    SUBLW   ENC_DOOR_CLOSE
    BTFSC   STATUS, Z
    GOTO    E3_REQ_DOOR_CLOSE
    RETURN

E3_REQ_FLOOR_0:
    MOVF    ELEV3_CURRENT, F
    BTFSC   STATUS, Z
    RETURN
    MOVF    ELEV3_STATE, W
    SUBLW   ST_IDLE
    BTFSS   STATUS, Z
    RETURN
    CLRF    ELEV3_TARGET
    GOTO    E3_START_MOVE
E3_REQ_FLOOR_1:
    MOVF    ELEV3_CURRENT, W
    SUBLW   .1
    BTFSC   STATUS, Z
    RETURN
    MOVF    ELEV3_STATE, W
    SUBLW   ST_IDLE
    BTFSS   STATUS, Z
    RETURN
    MOVLW   .1
    MOVWF   ELEV3_TARGET
    GOTO    E3_START_MOVE
E3_REQ_FLOOR_2:
    MOVF    ELEV3_CURRENT, W
    SUBLW   .2
    BTFSC   STATUS, Z
    RETURN
    MOVF    ELEV3_STATE, W
    SUBLW   ST_IDLE
    BTFSS   STATUS, Z
    RETURN
    MOVLW   .2
    MOVWF   ELEV3_TARGET
    GOTO    E3_START_MOVE

E3_START_MOVE:
    MOVF    ELEV3_CURRENT, W
    SUBWF   ELEV3_TARGET, W
    BTFSC   STATUS, C
    GOTO    E3_GO_UP
    GOTO    E3_GO_DOWN
E3_GO_UP:
    MOVLW   ST_MOVING_UP
    MOVWF   ELEV3_STATE
    MOVLW   CMD_MOTOR_UP
    MOVWF   MOTOR_CMD
    CALL    ELEV3_SET_MOTOR
    CLRF    ELEV3_TIMER_H
    MOVLW   TIMER_FLOOR_VAL
    MOVWF   ELEV3_TIMER_L
    RETURN
E3_GO_DOWN:
    MOVLW   ST_MOVING_DOWN
    MOVWF   ELEV3_STATE
    MOVLW   CMD_MOTOR_DOWN
    MOVWF   MOTOR_CMD
    CALL    ELEV3_SET_MOTOR
    CLRF    ELEV3_TIMER_H
    MOVLW   TIMER_FLOOR_VAL
    MOVWF   ELEV3_TIMER_L
    RETURN

E3_REQ_DOOR_OPEN:
    MOVF    ELEV3_STATE, W
    SUBLW   ST_IDLE
    BTFSS   STATUS, Z
    RETURN
    ; Safety: don't open door if not at a floor
    MOVF    SENSOR_FLOOR3_POS, F
    BTFSC   STATUS, Z
    RETURN                          ; Floor sensor=0, not at floor!
    MOVLW   ST_DOOR_OPENING
    MOVWF   ELEV3_STATE
    MOVLW   CMD_DOOR_OPEN
    MOVWF   MOTOR_CMD
    CALL    ELEV3_SET_MOTOR
    CLRF    ELEV3_TIMER_H
    MOVLW   TIMER_DOOR_VAL
    MOVWF   ELEV3_TIMER_L
    RETURN
E3_REQ_DOOR_CLOSE:
    MOVF    ELEV3_STATE, W
    SUBLW   ST_DOOR_OPEN_WAIT
    BTFSS   STATUS, Z
    RETURN
    ; Safety: don't close if overweight
    MOVF    SENSOR_OVERWEIGHT3, F
    BTFSS   STATUS, Z
    RETURN
    ; Safety: don't close if IR obstacle
    MOVF    SENSOR_IR3_OBSTACLE, F
    BTFSS   STATUS, Z
    RETURN
    MOVLW   ST_DOOR_CLOSING
    MOVWF   ELEV3_STATE
    MOVLW   CMD_DOOR_CLOSE
    MOVWF   MOTOR_CMD
    CALL    ELEV3_SET_MOTOR
    CLRF    ELEV3_TIMER_H
    MOVLW   TIMER_DOOR_VAL
    MOVWF   ELEV3_TIMER_L
    RETURN

;=============================================================================
; NON-BLOCKING TIMERS
;=============================================================================

DEC_ELEV1_TIMER:
    MOVF    ELEV1_TIMER_H, F
    BTFSS   STATUS, Z
    GOTO    DE1T_H
    MOVF    ELEV1_TIMER_L, F
    BTFSS   STATUS, Z
    GOTO    DE1T_L
    RETLW   .1                  ; Expired
DE1T_L:
    DECF    ELEV1_TIMER_L, F
    RETLW   .0
DE1T_H:
    MOVF    ELEV1_TIMER_L, F
    BTFSS   STATUS, Z
    GOTO    DE1T_L
    DECF    ELEV1_TIMER_H, F
    MOVLW   D'255'
    MOVWF   ELEV1_TIMER_L
    RETLW   .0

DEC_ELEV2_TIMER:
    MOVF    ELEV2_TIMER_H, F
    BTFSS   STATUS, Z
    GOTO    DE2T_H
    MOVF    ELEV2_TIMER_L, F
    BTFSS   STATUS, Z
    GOTO    DE2T_L
    RETLW   .1
DE2T_L:
    DECF    ELEV2_TIMER_L, F
    RETLW   .0
DE2T_H:
    MOVF    ELEV2_TIMER_L, F
    BTFSS   STATUS, Z
    GOTO    DE2T_L
    DECF    ELEV2_TIMER_H, F
    MOVLW   D'255'
    MOVWF   ELEV2_TIMER_L
    RETLW   .0

DEC_ELEV3_TIMER:
    MOVF    ELEV3_TIMER_H, F
    BTFSS   STATUS, Z
    GOTO    DE3T_H
    MOVF    ELEV3_TIMER_L, F
    BTFSS   STATUS, Z
    GOTO    DE3T_L
    RETLW   .1
DE3T_L:
    DECF    ELEV3_TIMER_L, F
    RETLW   .0
DE3T_H:
    MOVF    ELEV3_TIMER_L, F
    BTFSS   STATUS, Z
    GOTO    DE3T_L
    DECF    ELEV3_TIMER_H, F
    MOVLW   D'255'
    MOVWF   ELEV3_TIMER_L
    RETLW   .0

;=============================================================================
; ELEVATOR STATE MACHINES (Non-Blocking)
;=============================================================================

;--- ELEVATOR 1 ---
UPDATE_ELEV1:
    MOVF    ELEV1_STATE, W
    SUBLW   ST_IDLE
    BTFSC   STATUS, Z
    RETURN
    
    MOVF    ELEV1_STATE, W
    SUBLW   ST_MOVING_UP
    BTFSC   STATUS, Z
    GOTO    E1_ST_MOVING_UP
    MOVF    ELEV1_STATE, W
    SUBLW   ST_MOVING_DOWN
    BTFSC   STATUS, Z
    GOTO    E1_ST_MOVING_DOWN
    MOVF    ELEV1_STATE, W
    SUBLW   ST_ARRIVED
    BTFSC   STATUS, Z
    GOTO    E1_ST_ARRIVED
    MOVF    ELEV1_STATE, W
    SUBLW   ST_BUZZER
    BTFSC   STATUS, Z
    GOTO    E1_ST_BUZZER
    MOVF    ELEV1_STATE, W
    SUBLW   ST_DOOR_OPENING
    BTFSC   STATUS, Z
    GOTO    E1_ST_DOOR_OPENING
    MOVF    ELEV1_STATE, W
    SUBLW   ST_DOOR_OPEN_WAIT
    BTFSC   STATUS, Z
    GOTO    E1_ST_DOOR_OPEN_WAIT
    MOVF    ELEV1_STATE, W
    SUBLW   ST_DOOR_CLOSING
    BTFSC   STATUS, Z
    GOTO    E1_ST_DOOR_CLOSING
    RETURN

E1_ST_MOVING_UP:
    CALL    DEC_ELEV1_TIMER
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN
    INCF    ELEV1_CURRENT, F
    MOVF    ELEV1_CURRENT, W
    SUBWF   ELEV1_TARGET, W
    BTFSC   STATUS, Z
    GOTO    E1_REACHED_TARGET
    CLRF    ELEV1_TIMER_H
    MOVLW   TIMER_FLOOR_VAL
    MOVWF   ELEV1_TIMER_L
    RETURN

E1_ST_MOVING_DOWN:
    CALL    DEC_ELEV1_TIMER
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN
    DECF    ELEV1_CURRENT, F
    MOVF    ELEV1_CURRENT, W
    SUBWF   ELEV1_TARGET, W
    BTFSC   STATUS, Z
    GOTO    E1_REACHED_TARGET
    CLRF    ELEV1_TIMER_H
    MOVLW   TIMER_FLOOR_VAL
    MOVWF   ELEV1_TIMER_L
    RETURN

E1_REACHED_TARGET:
    CALL    ELEV1_MOTOR_IDLE
    MOVLW   ST_ARRIVED
    MOVWF   ELEV1_STATE
    RETURN

E1_ST_ARRIVED:
    MOVLW   CMD_BUZZER
    MOVWF   MOTOR_CMD
    CALL    ELEV1_SET_MOTOR
    CLRF    ELEV1_TIMER_H
    MOVLW   TIMER_BUZZ_VAL
    MOVWF   ELEV1_TIMER_L
    MOVLW   ST_BUZZER
    MOVWF   ELEV1_STATE
    RETURN

E1_ST_BUZZER:
    CALL    DEC_ELEV1_TIMER
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN
    MOVLW   CMD_DOOR_OPEN
    MOVWF   MOTOR_CMD
    CALL    ELEV1_SET_MOTOR
    CLRF    ELEV1_TIMER_H
    MOVLW   TIMER_DOOR_VAL
    MOVWF   ELEV1_TIMER_L
    MOVLW   ST_DOOR_OPENING
    MOVWF   ELEV1_STATE
    RETURN

E1_ST_DOOR_OPENING:
    CALL    DEC_ELEV1_TIMER
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN
    CALL    ELEV1_MOTOR_IDLE
    CLRF    ELEV1_TIMER_H
    MOVLW   TIMER_WAIT_VAL
    MOVWF   ELEV1_TIMER_L
    MOVLW   ST_DOOR_OPEN_WAIT
    MOVWF   ELEV1_STATE
    RETURN

E1_ST_DOOR_OPEN_WAIT:
    ; Safety: don't auto-close if overweight or IR obstacle
    MOVF    SENSOR_OVERWEIGHT1, F
    BTFSS   STATUS, Z
    GOTO    E1_RESET_WAIT_TIMER     ; Overweight! Reset timer, stay open
    MOVF    SENSOR_IR1_OBSTACLE, F
    BTFSS   STATUS, Z
    GOTO    E1_RESET_WAIT_TIMER     ; Obstacle! Reset timer, stay open
    ; Safe to count down
    CALL    DEC_ELEV1_TIMER
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN
    MOVLW   CMD_DOOR_CLOSE
    MOVWF   MOTOR_CMD
    CALL    ELEV1_SET_MOTOR
    CLRF    ELEV1_TIMER_H
    MOVLW   TIMER_DOOR_VAL
    MOVWF   ELEV1_TIMER_L
    MOVLW   ST_DOOR_CLOSING
    MOVWF   ELEV1_STATE
    RETURN

E1_RESET_WAIT_TIMER:
    ; Keep resetting timer while blocked
    CLRF    ELEV1_TIMER_H
    MOVLW   TIMER_WAIT_VAL
    MOVWF   ELEV1_TIMER_L
    RETURN

E1_ST_DOOR_CLOSING:
    ; Safety: check IR obstacle
    MOVF    SENSOR_IR1_OBSTACLE, W
    BTFSS   STATUS, Z
    GOTO    E1_OBSTACLE_REOPEN
    ; Safety: check overweight
    MOVF    SENSOR_OVERWEIGHT1, W
    BTFSS   STATUS, Z
    GOTO    E1_OBSTACLE_REOPEN
    CALL    DEC_ELEV1_TIMER
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN
    CALL    ELEV1_MOTOR_IDLE
    MOVLW   ST_IDLE
    MOVWF   ELEV1_STATE
    RETURN

E1_OBSTACLE_REOPEN:
    MOVLW   CMD_DOOR_OPEN
    MOVWF   MOTOR_CMD
    CALL    ELEV1_SET_MOTOR
    CLRF    ELEV1_TIMER_H
    MOVLW   TIMER_DOOR_VAL
    MOVWF   ELEV1_TIMER_L
    MOVLW   ST_DOOR_OPENING
    MOVWF   ELEV1_STATE
    RETURN

;--- ELEVATOR 2 ---
UPDATE_ELEV2:
    MOVF    ELEV2_STATE, W
    SUBLW   ST_IDLE
    BTFSC   STATUS, Z
    RETURN
    MOVF    ELEV2_STATE, W
    SUBLW   ST_MOVING_UP
    BTFSC   STATUS, Z
    GOTO    E2_ST_MOVING_UP
    MOVF    ELEV2_STATE, W
    SUBLW   ST_MOVING_DOWN
    BTFSC   STATUS, Z
    GOTO    E2_ST_MOVING_DOWN
    MOVF    ELEV2_STATE, W
    SUBLW   ST_ARRIVED
    BTFSC   STATUS, Z
    GOTO    E2_ST_ARRIVED
    MOVF    ELEV2_STATE, W
    SUBLW   ST_BUZZER
    BTFSC   STATUS, Z
    GOTO    E2_ST_BUZZER
    MOVF    ELEV2_STATE, W
    SUBLW   ST_DOOR_OPENING
    BTFSC   STATUS, Z
    GOTO    E2_ST_DOOR_OPENING
    MOVF    ELEV2_STATE, W
    SUBLW   ST_DOOR_OPEN_WAIT
    BTFSC   STATUS, Z
    GOTO    E2_ST_DOOR_OPEN_WAIT
    MOVF    ELEV2_STATE, W
    SUBLW   ST_DOOR_CLOSING
    BTFSC   STATUS, Z
    GOTO    E2_ST_DOOR_CLOSING
    RETURN

E2_ST_MOVING_UP:
    CALL    DEC_ELEV2_TIMER
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN
    INCF    ELEV2_CURRENT, F
    MOVF    ELEV2_CURRENT, W
    SUBWF   ELEV2_TARGET, W
    BTFSC   STATUS, Z
    GOTO    E2_REACHED_TARGET
    CLRF    ELEV2_TIMER_H
    MOVLW   TIMER_FLOOR_VAL
    MOVWF   ELEV2_TIMER_L
    RETURN

E2_ST_MOVING_DOWN:
    CALL    DEC_ELEV2_TIMER
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN
    DECF    ELEV2_CURRENT, F
    MOVF    ELEV2_CURRENT, W
    SUBWF   ELEV2_TARGET, W
    BTFSC   STATUS, Z
    GOTO    E2_REACHED_TARGET
    CLRF    ELEV2_TIMER_H
    MOVLW   TIMER_FLOOR_VAL
    MOVWF   ELEV2_TIMER_L
    RETURN

E2_REACHED_TARGET:
    CALL    ELEV2_MOTOR_IDLE
    MOVLW   ST_ARRIVED
    MOVWF   ELEV2_STATE
    RETURN

E2_ST_ARRIVED:
    MOVLW   CMD_BUZZER
    MOVWF   MOTOR_CMD
    CALL    ELEV2_SET_MOTOR
    CLRF    ELEV2_TIMER_H
    MOVLW   TIMER_BUZZ_VAL
    MOVWF   ELEV2_TIMER_L
    MOVLW   ST_BUZZER
    MOVWF   ELEV2_STATE
    RETURN

E2_ST_BUZZER:
    CALL    DEC_ELEV2_TIMER
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN
    MOVLW   CMD_DOOR_OPEN
    MOVWF   MOTOR_CMD
    CALL    ELEV2_SET_MOTOR
    CLRF    ELEV2_TIMER_H
    MOVLW   TIMER_DOOR_VAL
    MOVWF   ELEV2_TIMER_L
    MOVLW   ST_DOOR_OPENING
    MOVWF   ELEV2_STATE
    RETURN

E2_ST_DOOR_OPENING:
    CALL    DEC_ELEV2_TIMER
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN
    CALL    ELEV2_MOTOR_IDLE
    CLRF    ELEV2_TIMER_H
    MOVLW   TIMER_WAIT_VAL
    MOVWF   ELEV2_TIMER_L
    MOVLW   ST_DOOR_OPEN_WAIT
    MOVWF   ELEV2_STATE
    RETURN

E2_ST_DOOR_OPEN_WAIT:
    ; Safety: don't auto-close if overweight or IR
    MOVF    SENSOR_OVERWEIGHT2, F
    BTFSS   STATUS, Z
    GOTO    E2_RESET_WAIT_TIMER
    MOVF    SENSOR_IR2_OBSTACLE, F
    BTFSS   STATUS, Z
    GOTO    E2_RESET_WAIT_TIMER
    CALL    DEC_ELEV2_TIMER
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN
    MOVLW   CMD_DOOR_CLOSE
    MOVWF   MOTOR_CMD
    CALL    ELEV2_SET_MOTOR
    CLRF    ELEV2_TIMER_H
    MOVLW   TIMER_DOOR_VAL
    MOVWF   ELEV2_TIMER_L
    MOVLW   ST_DOOR_CLOSING
    MOVWF   ELEV2_STATE
    RETURN

E2_RESET_WAIT_TIMER:
    CLRF    ELEV2_TIMER_H
    MOVLW   TIMER_WAIT_VAL
    MOVWF   ELEV2_TIMER_L
    RETURN

E2_ST_DOOR_CLOSING:
    ; Safety: check IR obstacle
    MOVF    SENSOR_IR2_OBSTACLE, W
    BTFSS   STATUS, Z
    GOTO    E2_OBSTACLE_REOPEN
    ; Safety: check overweight
    MOVF    SENSOR_OVERWEIGHT2, W
    BTFSS   STATUS, Z
    GOTO    E2_OBSTACLE_REOPEN
    CALL    DEC_ELEV2_TIMER
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN
    CALL    ELEV2_MOTOR_IDLE
    MOVLW   ST_IDLE
    MOVWF   ELEV2_STATE
    RETURN

E2_OBSTACLE_REOPEN:
    MOVLW   CMD_DOOR_OPEN
    MOVWF   MOTOR_CMD
    CALL    ELEV2_SET_MOTOR
    CLRF    ELEV2_TIMER_H
    MOVLW   TIMER_DOOR_VAL
    MOVWF   ELEV2_TIMER_L
    MOVLW   ST_DOOR_OPENING
    MOVWF   ELEV2_STATE
    RETURN

;--- ELEVATOR 3 ---
UPDATE_ELEV3:
    MOVF    ELEV3_STATE, W
    SUBLW   ST_IDLE
    BTFSC   STATUS, Z
    RETURN
    MOVF    ELEV3_STATE, W
    SUBLW   ST_MOVING_UP
    BTFSC   STATUS, Z
    GOTO    E3_ST_MOVING_UP
    MOVF    ELEV3_STATE, W
    SUBLW   ST_MOVING_DOWN
    BTFSC   STATUS, Z
    GOTO    E3_ST_MOVING_DOWN
    MOVF    ELEV3_STATE, W
    SUBLW   ST_ARRIVED
    BTFSC   STATUS, Z
    GOTO    E3_ST_ARRIVED
    MOVF    ELEV3_STATE, W
    SUBLW   ST_BUZZER
    BTFSC   STATUS, Z
    GOTO    E3_ST_BUZZER
    MOVF    ELEV3_STATE, W
    SUBLW   ST_DOOR_OPENING
    BTFSC   STATUS, Z
    GOTO    E3_ST_DOOR_OPENING
    MOVF    ELEV3_STATE, W
    SUBLW   ST_DOOR_OPEN_WAIT
    BTFSC   STATUS, Z
    GOTO    E3_ST_DOOR_OPEN_WAIT
    MOVF    ELEV3_STATE, W
    SUBLW   ST_DOOR_CLOSING
    BTFSC   STATUS, Z
    GOTO    E3_ST_DOOR_CLOSING
    RETURN

E3_ST_MOVING_UP:
    CALL    DEC_ELEV3_TIMER
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN
    INCF    ELEV3_CURRENT, F
    MOVF    ELEV3_CURRENT, W
    SUBWF   ELEV3_TARGET, W
    BTFSC   STATUS, Z
    GOTO    E3_REACHED_TARGET
    CLRF    ELEV3_TIMER_H
    MOVLW   TIMER_FLOOR_VAL
    MOVWF   ELEV3_TIMER_L
    RETURN

E3_ST_MOVING_DOWN:
    CALL    DEC_ELEV3_TIMER
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN
    DECF    ELEV3_CURRENT, F
    MOVF    ELEV3_CURRENT, W
    SUBWF   ELEV3_TARGET, W
    BTFSC   STATUS, Z
    GOTO    E3_REACHED_TARGET
    CLRF    ELEV3_TIMER_H
    MOVLW   TIMER_FLOOR_VAL
    MOVWF   ELEV3_TIMER_L
    RETURN

E3_REACHED_TARGET:
    CALL    ELEV3_MOTOR_IDLE
    MOVLW   ST_ARRIVED
    MOVWF   ELEV3_STATE
    RETURN

E3_ST_ARRIVED:
    MOVLW   CMD_BUZZER
    MOVWF   MOTOR_CMD
    CALL    ELEV3_SET_MOTOR
    CLRF    ELEV3_TIMER_H
    MOVLW   TIMER_BUZZ_VAL
    MOVWF   ELEV3_TIMER_L
    MOVLW   ST_BUZZER
    MOVWF   ELEV3_STATE
    RETURN

E3_ST_BUZZER:
    CALL    DEC_ELEV3_TIMER
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN
    MOVLW   CMD_DOOR_OPEN
    MOVWF   MOTOR_CMD
    CALL    ELEV3_SET_MOTOR
    CLRF    ELEV3_TIMER_H
    MOVLW   TIMER_DOOR_VAL
    MOVWF   ELEV3_TIMER_L
    MOVLW   ST_DOOR_OPENING
    MOVWF   ELEV3_STATE
    RETURN

E3_ST_DOOR_OPENING:
    CALL    DEC_ELEV3_TIMER
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN
    CALL    ELEV3_MOTOR_IDLE
    CLRF    ELEV3_TIMER_H
    MOVLW   TIMER_WAIT_VAL
    MOVWF   ELEV3_TIMER_L
    MOVLW   ST_DOOR_OPEN_WAIT
    MOVWF   ELEV3_STATE
    RETURN

E3_ST_DOOR_OPEN_WAIT:
    ; Safety: don't auto-close if overweight or IR
    MOVF    SENSOR_OVERWEIGHT3, F
    BTFSS   STATUS, Z
    GOTO    E3_RESET_WAIT_TIMER
    MOVF    SENSOR_IR3_OBSTACLE, F
    BTFSS   STATUS, Z
    GOTO    E3_RESET_WAIT_TIMER
    CALL    DEC_ELEV3_TIMER
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN
    MOVLW   CMD_DOOR_CLOSE
    MOVWF   MOTOR_CMD
    CALL    ELEV3_SET_MOTOR
    CLRF    ELEV3_TIMER_H
    MOVLW   TIMER_DOOR_VAL
    MOVWF   ELEV3_TIMER_L
    MOVLW   ST_DOOR_CLOSING
    MOVWF   ELEV3_STATE
    RETURN

E3_RESET_WAIT_TIMER:
    CLRF    ELEV3_TIMER_H
    MOVLW   TIMER_WAIT_VAL
    MOVWF   ELEV3_TIMER_L
    RETURN

E3_ST_DOOR_CLOSING:
    ; Safety: check IR obstacle
    MOVF    SENSOR_IR3_OBSTACLE, W
    BTFSS   STATUS, Z
    GOTO    E3_OBSTACLE_REOPEN
    ; Safety: check overweight
    MOVF    SENSOR_OVERWEIGHT3, W
    BTFSS   STATUS, Z
    GOTO    E3_OBSTACLE_REOPEN
    CALL    DEC_ELEV3_TIMER
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN
    CALL    ELEV3_MOTOR_IDLE
    MOVLW   ST_IDLE
    MOVWF   ELEV3_STATE
    RETURN

E3_OBSTACLE_REOPEN:
    MOVLW   CMD_DOOR_OPEN
    MOVWF   MOTOR_CMD
    CALL    ELEV3_SET_MOTOR
    CLRF    ELEV3_TIMER_H
    MOVLW   TIMER_DOOR_VAL
    MOVWF   ELEV3_TIMER_L
    MOVLW   ST_DOOR_OPENING
    MOVWF   ELEV3_STATE
    RETURN

;=============================================================================
; FLOOR CALL SYSTEM - Read buttons from slave PICs via 3 wires per floor
;
; Floor 0: Data=RA0,RA1  Enable=RE0
; Floor 1: Data=RA2,RA3  Enable=RE1
; Floor 2: Data=RA4,RA5  Enable=RE2
;
; Data encoding:
;   00 = Patient/Visitor UP
;   01 = Patient/Visitor DOWN
;   10 = Hospital Personnel UP
;   11 = Hospital Personnel DOWN
;
; Elev1 & Elev2 = Patient/Visitor (pick closer idle one)
; Elev3 = Hospital Personnel
;=============================================================================

READ_FLOOR_CALLS:
    ; Read current enable states
    CLRF    FLOOR_EN_CURRENT
    BTFSC   PORTE, 0
    BSF     FLOOR_EN_CURRENT, 0     ; Floor 0 enable
    BTFSC   PORTE, 1
    BSF     FLOOR_EN_CURRENT, 1     ; Floor 1 enable
    BTFSC   PORTE, 2
    BSF     FLOOR_EN_CURRENT, 2     ; Floor 2 enable
    
    ; --- Check Floor 0 (rising edge on RE0) ---
    BTFSS   FLOOR_EN_CURRENT, 0     ; Is E0 HIGH now?
    GOTO    RFC_SKIP_F0
    BTFSC   FLOOR_EN_PREV, 0        ; Was it LOW before?
    GOTO    RFC_SKIP_F0             ; No, already seen this pulse
    ; Rising edge on Floor 0!
    CLRF    FLOOR_CALL_FLOOR        ; Floor = 0
    ; Read data from RA0, RA1
    CLRF    FLOOR_CALL_DATA
    BTFSC   PORTA, 0
    BSF     FLOOR_CALL_DATA, 0
    BTFSC   PORTA, 1
    BSF     FLOOR_CALL_DATA, 1
    CALL    DISPATCH_FLOOR_CALL
    
RFC_SKIP_F0:
    ; --- Check Floor 1 (rising edge on RE1) ---
    BTFSS   FLOOR_EN_CURRENT, 1
    GOTO    RFC_SKIP_F1
    BTFSC   FLOOR_EN_PREV, 1
    GOTO    RFC_SKIP_F1
    ; Rising edge on Floor 1!
    MOVLW   .1
    MOVWF   FLOOR_CALL_FLOOR        ; Floor = 1
    CLRF    FLOOR_CALL_DATA
    BTFSC   PORTA, 2
    BSF     FLOOR_CALL_DATA, 0
    BTFSC   PORTA, 3
    BSF     FLOOR_CALL_DATA, 1
    CALL    DISPATCH_FLOOR_CALL
    
RFC_SKIP_F1:
    ; --- Check Floor 2 (rising edge on RE2) ---
    BTFSS   FLOOR_EN_CURRENT, 2
    GOTO    RFC_SKIP_F2
    BTFSC   FLOOR_EN_PREV, 2
    GOTO    RFC_SKIP_F2
    ; Rising edge on Floor 2!
    MOVLW   .2
    MOVWF   FLOOR_CALL_FLOOR        ; Floor = 2
    CLRF    FLOOR_CALL_DATA
    BTFSC   PORTA, 4
    BSF     FLOOR_CALL_DATA, 0
    BTFSC   PORTA, 5
    BSF     FLOOR_CALL_DATA, 1
    CALL    DISPATCH_FLOOR_CALL
    
RFC_SKIP_F2:
    ; Save current enables as previous
    MOVF    FLOOR_EN_CURRENT, W
    MOVWF   FLOOR_EN_PREV
    RETURN

;-----------------------------------------------------------------------------
; DISPATCH_FLOOR_CALL - Assign call to correct elevator
; Input: FLOOR_CALL_FLOOR = calling floor (0,1,2)
;        FLOOR_CALL_DATA  = 00=PV_UP, 01=PV_DN, 10=HP_UP, 11=HP_DN
;-----------------------------------------------------------------------------
DISPATCH_FLOOR_CALL:
    ; Check bit 1: 0=Patient/Visitor, 1=Hospital Personnel
    BTFSC   FLOOR_CALL_DATA, 1
    GOTO    DFC_PERSONNEL           ; Hospital Personnel ? Elevator 3
    
    ; --- Patient/Visitor ? pick closer idle elevator (1 or 2) ---
    GOTO    DFC_PATIENT

;-----------------------------------------------------------------------------
; Hospital Personnel ? Elevator 3
;-----------------------------------------------------------------------------
DFC_PERSONNEL:
    ; Only if Elev3 is idle
    MOVF    ELEV3_STATE, W
    SUBLW   ST_IDLE
    BTFSS   STATUS, Z
    RETURN                          ; Elev3 busy, ignore
    ; Already at this floor?
    MOVF    FLOOR_CALL_FLOOR, W
    SUBWF   ELEV3_CURRENT, W
    BTFSC   STATUS, Z
    RETURN                          ; Already here
    ; Set target
    MOVF    FLOOR_CALL_FLOOR, W
    MOVWF   ELEV3_TARGET
    ; Determine direction
    MOVF    ELEV3_CURRENT, W
    SUBWF   ELEV3_TARGET, W
    BTFSC   STATUS, C
    GOTO    DFC_HP_UP
    GOTO    DFC_HP_DOWN

DFC_HP_UP:
    MOVLW   ST_MOVING_UP
    MOVWF   ELEV3_STATE
    MOVLW   CMD_MOTOR_UP
    MOVWF   MOTOR_CMD
    CALL    ELEV3_SET_MOTOR
    CLRF    ELEV3_TIMER_H
    MOVLW   TIMER_FLOOR_VAL
    MOVWF   ELEV3_TIMER_L
    RETURN

DFC_HP_DOWN:
    MOVLW   ST_MOVING_DOWN
    MOVWF   ELEV3_STATE
    MOVLW   CMD_MOTOR_DOWN
    MOVWF   MOTOR_CMD
    CALL    ELEV3_SET_MOTOR
    CLRF    ELEV3_TIMER_H
    MOVLW   TIMER_FLOOR_VAL
    MOVWF   ELEV3_TIMER_L
    RETURN

;-----------------------------------------------------------------------------
; Patient/Visitor ? pick closer idle elevator (Elev1 or Elev2)
; If both idle: pick closer one
; If one idle: use that one
; If both busy: ignore call
;-----------------------------------------------------------------------------
DFC_PATIENT:
    ; Check which elevators are idle
    MOVF    ELEV1_STATE, W
    SUBLW   ST_IDLE
    BTFSS   STATUS, Z
    GOTO    DFC_E1_BUSY
    ; Elev1 is idle
    MOVF    ELEV2_STATE, W
    SUBLW   ST_IDLE
    BTFSS   STATUS, Z
    GOTO    DFC_USE_E1              ; Only Elev1 idle, use it
    ; Both idle - pick closer one
    GOTO    DFC_PICK_CLOSER

DFC_E1_BUSY:
    ; Elev1 busy, check Elev2
    MOVF    ELEV2_STATE, W
    SUBLW   ST_IDLE
    BTFSS   STATUS, Z
    RETURN                          ; Both busy, ignore
    GOTO    DFC_USE_E2              ; Only Elev2 idle

;-----------------------------------------------------------------------------
; Both idle - calculate distance, pick closer
;-----------------------------------------------------------------------------
DFC_PICK_CLOSER:
    ; Distance = |current - target|
    ; Elev1 distance
    MOVF    FLOOR_CALL_FLOOR, W
    SUBWF   ELEV1_CURRENT, W
    BTFSC   STATUS, C
    GOTO    DFC_E1_POS
    ; Negative: negate (0 - W)
    SUBLW   .0
DFC_E1_POS:
    MOVWF   ELEV1_DIST
    
    ; Elev2 distance
    MOVF    FLOOR_CALL_FLOOR, W
    SUBWF   ELEV2_CURRENT, W
    BTFSC   STATUS, C
    GOTO    DFC_E2_POS
    SUBLW   .0
DFC_E2_POS:
    MOVWF   ELEV2_DIST
    
    ; Compare: if Elev1_dist <= Elev2_dist, use Elev1
    MOVF    ELEV2_DIST, W
    SUBWF   ELEV1_DIST, W
    BTFSS   STATUS, C
    GOTO    DFC_USE_E1              ; Elev1 closer or equal
    GOTO    DFC_USE_E2              ; Elev2 closer

;-----------------------------------------------------------------------------
; Use Elevator 1 for patient/visitor call
;-----------------------------------------------------------------------------
DFC_USE_E1:
    ; Already at this floor?
    MOVF    FLOOR_CALL_FLOOR, W
    SUBWF   ELEV1_CURRENT, W
    BTFSC   STATUS, Z
    RETURN
    ; Set target
    MOVF    FLOOR_CALL_FLOOR, W
    MOVWF   ELEV1_TARGET
    ; Direction
    MOVF    ELEV1_CURRENT, W
    SUBWF   ELEV1_TARGET, W
    BTFSC   STATUS, C
    GOTO    DFC_E1_UP
    GOTO    DFC_E1_DOWN

DFC_E1_UP:
    MOVLW   ST_MOVING_UP
    MOVWF   ELEV1_STATE
    MOVLW   CMD_MOTOR_UP
    MOVWF   MOTOR_CMD
    CALL    ELEV1_SET_MOTOR
    CLRF    ELEV1_TIMER_H
    MOVLW   TIMER_FLOOR_VAL
    MOVWF   ELEV1_TIMER_L
    RETURN

DFC_E1_DOWN:
    MOVLW   ST_MOVING_DOWN
    MOVWF   ELEV1_STATE
    MOVLW   CMD_MOTOR_DOWN
    MOVWF   MOTOR_CMD
    CALL    ELEV1_SET_MOTOR
    CLRF    ELEV1_TIMER_H
    MOVLW   TIMER_FLOOR_VAL
    MOVWF   ELEV1_TIMER_L
    RETURN

;-----------------------------------------------------------------------------
; Use Elevator 2 for patient/visitor call
;-----------------------------------------------------------------------------
DFC_USE_E2:
    MOVF    FLOOR_CALL_FLOOR, W
    SUBWF   ELEV2_CURRENT, W
    BTFSC   STATUS, Z
    RETURN
    MOVF    FLOOR_CALL_FLOOR, W
    MOVWF   ELEV2_TARGET
    MOVF    ELEV2_CURRENT, W
    SUBWF   ELEV2_TARGET, W
    BTFSC   STATUS, C
    GOTO    DFC_E2_UP
    GOTO    DFC_E2_DOWN

DFC_E2_UP:
    MOVLW   ST_MOVING_UP
    MOVWF   ELEV2_STATE
    MOVLW   CMD_MOTOR_UP
    MOVWF   MOTOR_CMD
    CALL    ELEV2_SET_MOTOR
    CLRF    ELEV2_TIMER_H
    MOVLW   TIMER_FLOOR_VAL
    MOVWF   ELEV2_TIMER_L
    RETURN

DFC_E2_DOWN:
    MOVLW   ST_MOVING_DOWN
    MOVWF   ELEV2_STATE
    MOVLW   CMD_MOTOR_DOWN
    MOVWF   MOTOR_CMD
    CALL    ELEV2_SET_MOTOR
    CLRF    ELEV2_TIMER_H
    MOVLW   TIMER_FLOOR_VAL
    MOVWF   ELEV2_TIMER_L
    RETURN

;=============================================================================
; MOTOR CONTROL (74HC138 Decoders)
;=============================================================================

ELEV1_SET_MOTOR:
    MOVF    MOTOR_CMD, W
    MOVWF   TEMP
    BCF     PORTB, 0
    BCF     PORTB, 1
    BCF     PORTB, 2
    BTFSC   TEMP, 0
    BSF     PORTB, 0
    BTFSC   TEMP, 1
    BSF     PORTB, 1
    BTFSC   TEMP, 2
    BSF     PORTB, 2
    RETURN

ELEV1_MOTOR_IDLE:
    MOVLW   CMD_IDLE
    MOVWF   MOTOR_CMD
    CALL    ELEV1_SET_MOTOR
    RETURN

ELEV2_SET_MOTOR:
    MOVF    MOTOR_CMD, W
    MOVWF   TEMP
    BCF     PORTB, 3
    BCF     PORTB, 4
    BCF     PORTB, 5
    BTFSC   TEMP, 0
    BSF     PORTB, 3
    BTFSC   TEMP, 1
    BSF     PORTB, 4
    BTFSC   TEMP, 2
    BSF     PORTB, 5
    RETURN

ELEV2_MOTOR_IDLE:
    MOVLW   CMD_IDLE
    MOVWF   MOTOR_CMD
    CALL    ELEV2_SET_MOTOR
    RETURN

ELEV3_SET_MOTOR:
    MOVF    MOTOR_CMD, W
    MOVWF   TEMP
    BCF     PORTB, 6
    BCF     PORTB, 7
    BCF     PORTC, 0
    BTFSC   TEMP, 0
    BSF     PORTB, 6
    BTFSC   TEMP, 1
    BSF     PORTB, 7
    BTFSC   TEMP, 2
    BSF     PORTC, 0
    RETURN

ELEV3_MOTOR_IDLE:
    MOVLW   CMD_IDLE
    MOVWF   MOTOR_CMD
    CALL    ELEV3_SET_MOTOR
    RETURN

;=============================================================================
; DELAY
;=============================================================================

DELAY_1MS:
    MOVLW   D'200'
    MOVWF   DELAY_COUNT1
D1MS_LP:
    NOP
    NOP
    NOP
    DECFSZ  DELAY_COUNT1, F
    GOTO    D1MS_LP
    RETURN

;=============================================================================
    END
;=============================================================================
