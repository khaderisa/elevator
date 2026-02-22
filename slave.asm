;=============================================================================
;  SLAVE PIC16F877A - UART RX + 3 LCD + Floor Call Buttons
;
;  Same code runs on all 3 floor slave PICs
;
;  UART Protocol (from Master):
;    Byte 0: 0xAA (sync)
;    Byte 1: Elev1 [state:4 | floor:4]
;    Byte 2: Elev2 [state:4 | floor:4]
;    Byte 3: Elev3 [state:4 | floor:4]
;
;  Floor Call Buttons (active LOW, internal pull-ups):
;    RB0 (pin33): Patient/Visitor UP
;    RB1 (pin34): Patient/Visitor DOWN
;    RB2 (pin35): Hospital Personnel UP
;    RB3 (pin36): Hospital Personnel DOWN
;
;  Data Output to Master (3 wires):
;    RA0 (pin2): Data bit 0       00=PV_UP, 01=PV_DN
;    RA1 (pin3): Data bit 1       10=HP_UP, 11=HP_DN
;    RA2 (pin4): Enable (pulse HIGH on button press)
;
;  LCDs:
;    RC7 (pin26): UART RX
;    LCD1: RS=RB5, E=RB6, D4=RB7, D5=RC0, D6=RC1, D7=RC2
;    LCD2: RS=RC3, E=RC4, D4=RC5, D5=RA3(pin5), D6=RD0, D7=RD1
;    LCD3: RS=RD2, E=RD3, D4=RD4, D5=RD5, D6=RD6, D7=RD7
;
;  Crystal: 4 MHz
;=============================================================================

    LIST        P=16F877A
    #include    <P16F877A.INC>

    __CONFIG    _FOSC_XT & _WDTE_OFF & _PWRTE_ON & _BOREN_ON & _LVP_OFF & _CPD_OFF & _WRT_OFF & _CP_OFF

;-----------------------------------------------------------------------------
; LCD Pin Definitions
;-----------------------------------------------------------------------------
#define LCD1_D5     PORTC, 0
#define LCD1_D6     PORTC, 1
#define LCD1_D7     PORTC, 2

#define LCD2_RS     PORTC, 3
#define LCD2_EN     PORTC, 4
#define LCD2_D4     PORTC, 5
#define LCD2_D5     PORTA, 3        ; RA3 (pin 5)
#define LCD2_D6     PORTD, 0
#define LCD2_D7     PORTD, 1

#define LCD3_RS     PORTD, 2
#define LCD3_EN     PORTD, 3
#define LCD3_D4     PORTD, 4
#define LCD3_D5     PORTD, 5
#define LCD3_D6     PORTD, 6
#define LCD3_D7     PORTD, 7

;-----------------------------------------------------------------------------
; Constants
;-----------------------------------------------------------------------------
#define UART_SYNC       0xAA
#define UART_BAUD_VAL   D'25'

#define ST_IDLE             D'0'
#define ST_MOVING_UP        D'1'
#define ST_MOVING_DOWN      D'2'
#define ST_ARRIVED          D'3'
#define ST_BUZZER           D'4'
#define ST_DOOR_OPENING     D'5'
#define ST_DOOR_OPEN_WAIT   D'6'
#define ST_DOOR_CLOSING     D'7'

;-----------------------------------------------------------------------------
; Variables
;-----------------------------------------------------------------------------
    CBLOCK  0x20
        LCD_DATA:1
        LCD_TEMP:1
        DELAY_COUNT1:1
        DELAY_COUNT2:1
        TABLE_INDEX:1
        CHAR_TEMP:1
        PORTB_SHADOW:1
        
        UART_RX_BYTE:1
        UART_RX_STATE:1         ; 0=wait sync, 1=E1, 2=E2, 3=E3
        UART_TIMEOUT:1
        UART_PACKET_READY:1
        
        ELEV1_DATA:1
        ELEV2_DATA:1
        ELEV3_DATA:1
        
        ELEV1_DATA_PREV:1
        ELEV2_DATA_PREV:1
        ELEV3_DATA_PREV:1
        
        CURRENT_STATE:1
        CURRENT_FLOOR:1
        
        ; Floor call buttons
        BTN_CURRENT:1           ; Current button reading
        BTN_PREVIOUS:1          ; Previous (for edge detection)
        BTN_PRESSED:1           ; Newly pressed buttons
        ENABLE_TIMER:1          ; Enable pulse duration counter
        
        TEMP:1
    ENDC

;=============================================================================
    ORG     0x0000
    GOTO    MAIN

    ORG     0x0004
    RETFIE

;=============================================================================
; String Tables - ALL within page 0 (0x0000-0x00FF)
; Each: ADDWF(1) + 16 chars DT(16) + null(1) = 18 words
; 12 strings × 18 = 216 words. Start 0x0010, end ~0x00F7. Fits!
;=============================================================================
    ORG     0x0010

STR_IDLE:
    ADDWF   PCL, F
    DT      "    IDLE        ", 0

STR_MOVING_UP:
    ADDWF   PCL, F
    DT      " MOVING UP   >> ", 0

STR_MOVING_DOWN:
    ADDWF   PCL, F
    DT      " MOVING DOWN << ", 0

STR_ARRIVED:
    ADDWF   PCL, F
    DT      "   ARRIVED!     ", 0

STR_BUZZER:
    ADDWF   PCL, F
    DT      "   * DING *     ", 0

STR_DOOR_OPENING:
    ADDWF   PCL, F
    DT      " DOOR OPENING.. ", 0

STR_DOOR_OPEN:
    ADDWF   PCL, F
    DT      "  DOOR OPEN     ", 0

STR_DOOR_CLOSING:
    ADDWF   PCL, F
    DT      " DOOR CLOSING.. ", 0

STR_FLOOR_0:
    ADDWF   PCL, F
    DT      "   Floor: 0     ", 0

STR_FLOOR_1:
    ADDWF   PCL, F
    DT      "   Floor: 1     ", 0

STR_FLOOR_2:
    ADDWF   PCL, F
    DT      "   Floor: 2     ", 0

STR_NO_DATA:
    ADDWF   PCL, F
    DT      " Waiting Link.. ", 0

;=============================================================================
; All code after string tables - safe from page 0 issues
;=============================================================================
    ORG     0x0200

;=============================================================================
; DELAY SUBROUTINES
;=============================================================================

DELAY_2US:
    NOP
    RETURN

DELAY_100US:
    MOVLW   D'32'
    MOVWF   DELAY_COUNT1
DL100:
    DECFSZ  DELAY_COUNT1, F
    GOTO    DL100
    RETURN

DELAY_2MS:
    MOVLW   D'4'
    MOVWF   DELAY_COUNT2
DL2MO:
    MOVLW   D'166'
    MOVWF   DELAY_COUNT1
DL2MI:
    DECFSZ  DELAY_COUNT1, F
    GOTO    DL2MI
    DECFSZ  DELAY_COUNT2, F
    GOTO    DL2MO
    RETURN

DELAY_5MS:
    MOVLW   D'10'
    MOVWF   DELAY_COUNT2
DL5MO:
    MOVLW   D'166'
    MOVWF   DELAY_COUNT1
DL5MI:
    DECFSZ  DELAY_COUNT1, F
    GOTO    DL5MI
    DECFSZ  DELAY_COUNT2, F
    GOTO    DL5MO
    RETURN

DELAY_50MS:
    MOVLW   D'100'
    MOVWF   DELAY_COUNT2
DL50O:
    MOVLW   D'166'
    MOVWF   DELAY_COUNT1
DL50I:
    DECFSZ  DELAY_COUNT1, F
    GOTO    DL50I
    DECFSZ  DELAY_COUNT2, F
    GOTO    DL50O
    RETURN

;=============================================================================
; LCD1 SUBROUTINES (PORTB shadow)
;=============================================================================

LCD1_SEND_NIBBLE:
    BCF     PORTB_SHADOW, 7
    BCF     LCD1_D5
    BCF     LCD1_D6
    BCF     LCD1_D7
    BTFSC   LCD_TEMP, 0
    BSF     PORTB_SHADOW, 7
    BTFSC   LCD_TEMP, 1
    BSF     LCD1_D5
    BTFSC   LCD_TEMP, 2
    BSF     LCD1_D6
    BTFSC   LCD_TEMP, 3
    BSF     LCD1_D7
    MOVF    PORTB_SHADOW, W
    MOVWF   PORTB
    BSF     PORTB_SHADOW, 6
    MOVF    PORTB_SHADOW, W
    MOVWF   PORTB
    CALL    DELAY_2US
    BCF     PORTB_SHADOW, 6
    MOVF    PORTB_SHADOW, W
    MOVWF   PORTB
    CALL    DELAY_100US
    RETURN

LCD1_SEND_CMD:
    BCF     PORTB_SHADOW, 5
    MOVF    PORTB_SHADOW, W
    MOVWF   PORTB
    SWAPF   LCD_DATA, W
    ANDLW   0x0F
    MOVWF   LCD_TEMP
    CALL    LCD1_SEND_NIBBLE
    MOVF    LCD_DATA, W
    ANDLW   0x0F
    MOVWF   LCD_TEMP
    CALL    LCD1_SEND_NIBBLE
    MOVF    LCD_DATA, W
    SUBLW   0x01
    BTFSC   STATUS, Z
    CALL    DELAY_2MS
    MOVF    LCD_DATA, W
    SUBLW   0x02
    BTFSC   STATUS, Z
    CALL    DELAY_2MS
    RETURN

LCD1_SEND_CHAR:
    BSF     PORTB_SHADOW, 5
    MOVF    PORTB_SHADOW, W
    MOVWF   PORTB
    SWAPF   LCD_DATA, W
    ANDLW   0x0F
    MOVWF   LCD_TEMP
    CALL    LCD1_SEND_NIBBLE
    MOVF    LCD_DATA, W
    ANDLW   0x0F
    MOVWF   LCD_TEMP
    CALL    LCD1_SEND_NIBBLE
    RETURN

LCD1_INIT:
    BCF     PORTB_SHADOW, 5
    BCF     PORTB_SHADOW, 6
    BCF     PORTB_SHADOW, 7
    MOVF    PORTB_SHADOW, W
    MOVWF   PORTB
    BCF     LCD1_D5
    BCF     LCD1_D6
    BCF     LCD1_D7
    CALL    DELAY_50MS
    BCF     PORTB_SHADOW, 5
    MOVF    PORTB_SHADOW, W
    MOVWF   PORTB
    MOVLW   0x03
    MOVWF   LCD_TEMP
    CALL    LCD1_SEND_NIBBLE
    CALL    DELAY_5MS
    MOVLW   0x03
    MOVWF   LCD_TEMP
    CALL    LCD1_SEND_NIBBLE
    CALL    DELAY_100US
    MOVLW   0x03
    MOVWF   LCD_TEMP
    CALL    LCD1_SEND_NIBBLE
    CALL    DELAY_100US
    MOVLW   0x02
    MOVWF   LCD_TEMP
    CALL    LCD1_SEND_NIBBLE
    CALL    DELAY_100US
    MOVLW   0x28
    MOVWF   LCD_DATA
    CALL    LCD1_SEND_CMD
    MOVLW   0x0C
    MOVWF   LCD_DATA
    CALL    LCD1_SEND_CMD
    MOVLW   0x01
    MOVWF   LCD_DATA
    CALL    LCD1_SEND_CMD
    MOVLW   0x06
    MOVWF   LCD_DATA
    CALL    LCD1_SEND_CMD
    RETURN

LCD1_LINE1:
    MOVLW   0x80
    MOVWF   LCD_DATA
    CALL    LCD1_SEND_CMD
    RETURN
LCD1_LINE2:
    MOVLW   0xC0
    MOVWF   LCD_DATA
    CALL    LCD1_SEND_CMD
    RETURN

;=============================================================================
; LCD2 SUBROUTINES
;=============================================================================

LCD2_SEND_NIBBLE:
    BCF     LCD2_D4
    BCF     LCD2_D5                     ; RA3 direct
    BCF     LCD2_D6
    BCF     LCD2_D7
    BTFSC   LCD_TEMP, 0
    BSF     LCD2_D4
    BTFSC   LCD_TEMP, 1
    BSF     LCD2_D5                     ; RA3 direct
    BTFSC   LCD_TEMP, 2
    BSF     LCD2_D6
    BTFSC   LCD_TEMP, 3
    BSF     LCD2_D7
    BSF     LCD2_EN
    CALL    DELAY_2US
    BCF     LCD2_EN
    CALL    DELAY_100US
    RETURN

LCD2_SEND_CMD:
    BCF     LCD2_RS
    SWAPF   LCD_DATA, W
    ANDLW   0x0F
    MOVWF   LCD_TEMP
    CALL    LCD2_SEND_NIBBLE
    MOVF    LCD_DATA, W
    ANDLW   0x0F
    MOVWF   LCD_TEMP
    CALL    LCD2_SEND_NIBBLE
    MOVF    LCD_DATA, W
    SUBLW   0x01
    BTFSC   STATUS, Z
    CALL    DELAY_2MS
    MOVF    LCD_DATA, W
    SUBLW   0x02
    BTFSC   STATUS, Z
    CALL    DELAY_2MS
    RETURN

LCD2_SEND_CHAR:
    BSF     LCD2_RS
    SWAPF   LCD_DATA, W
    ANDLW   0x0F
    MOVWF   LCD_TEMP
    CALL    LCD2_SEND_NIBBLE
    MOVF    LCD_DATA, W
    ANDLW   0x0F
    MOVWF   LCD_TEMP
    CALL    LCD2_SEND_NIBBLE
    RETURN

LCD2_INIT:
    BCF     LCD2_RS
    BCF     LCD2_EN
    BCF     LCD2_D4
    BCF     LCD2_D5                     ; RA3 direct
    BCF     LCD2_D6
    BCF     LCD2_D7
    CALL    DELAY_50MS
    BCF     LCD2_RS
    MOVLW   0x03
    MOVWF   LCD_TEMP
    CALL    LCD2_SEND_NIBBLE
    CALL    DELAY_5MS
    MOVLW   0x03
    MOVWF   LCD_TEMP
    CALL    LCD2_SEND_NIBBLE
    CALL    DELAY_100US
    MOVLW   0x03
    MOVWF   LCD_TEMP
    CALL    LCD2_SEND_NIBBLE
    CALL    DELAY_100US
    MOVLW   0x02
    MOVWF   LCD_TEMP
    CALL    LCD2_SEND_NIBBLE
    CALL    DELAY_100US
    MOVLW   0x28
    MOVWF   LCD_DATA
    CALL    LCD2_SEND_CMD
    MOVLW   0x0C
    MOVWF   LCD_DATA
    CALL    LCD2_SEND_CMD
    MOVLW   0x01
    MOVWF   LCD_DATA
    CALL    LCD2_SEND_CMD
    MOVLW   0x06
    MOVWF   LCD_DATA
    CALL    LCD2_SEND_CMD
    RETURN

LCD2_LINE1:
    MOVLW   0x80
    MOVWF   LCD_DATA
    CALL    LCD2_SEND_CMD
    RETURN
LCD2_LINE2:
    MOVLW   0xC0
    MOVWF   LCD_DATA
    CALL    LCD2_SEND_CMD
    RETURN

;=============================================================================
; LCD3 SUBROUTINES
;=============================================================================

LCD3_SEND_NIBBLE:
    BCF     LCD3_D4
    BCF     LCD3_D5
    BCF     LCD3_D6
    BCF     LCD3_D7
    BTFSC   LCD_TEMP, 0
    BSF     LCD3_D4
    BTFSC   LCD_TEMP, 1
    BSF     LCD3_D5
    BTFSC   LCD_TEMP, 2
    BSF     LCD3_D6
    BTFSC   LCD_TEMP, 3
    BSF     LCD3_D7
    BSF     LCD3_EN
    CALL    DELAY_2US
    BCF     LCD3_EN
    CALL    DELAY_100US
    RETURN

LCD3_SEND_CMD:
    BCF     LCD3_RS
    SWAPF   LCD_DATA, W
    ANDLW   0x0F
    MOVWF   LCD_TEMP
    CALL    LCD3_SEND_NIBBLE
    MOVF    LCD_DATA, W
    ANDLW   0x0F
    MOVWF   LCD_TEMP
    CALL    LCD3_SEND_NIBBLE
    MOVF    LCD_DATA, W
    SUBLW   0x01
    BTFSC   STATUS, Z
    CALL    DELAY_2MS
    MOVF    LCD_DATA, W
    SUBLW   0x02
    BTFSC   STATUS, Z
    CALL    DELAY_2MS
    RETURN

LCD3_SEND_CHAR:
    BSF     LCD3_RS
    SWAPF   LCD_DATA, W
    ANDLW   0x0F
    MOVWF   LCD_TEMP
    CALL    LCD3_SEND_NIBBLE
    MOVF    LCD_DATA, W
    ANDLW   0x0F
    MOVWF   LCD_TEMP
    CALL    LCD3_SEND_NIBBLE
    RETURN

LCD3_INIT:
    BCF     LCD3_RS
    BCF     LCD3_EN
    BCF     LCD3_D4
    BCF     LCD3_D5
    BCF     LCD3_D6
    BCF     LCD3_D7
    CALL    DELAY_50MS
    BCF     LCD3_RS
    MOVLW   0x03
    MOVWF   LCD_TEMP
    CALL    LCD3_SEND_NIBBLE
    CALL    DELAY_5MS
    MOVLW   0x03
    MOVWF   LCD_TEMP
    CALL    LCD3_SEND_NIBBLE
    CALL    DELAY_100US
    MOVLW   0x03
    MOVWF   LCD_TEMP
    CALL    LCD3_SEND_NIBBLE
    CALL    DELAY_100US
    MOVLW   0x02
    MOVWF   LCD_TEMP
    CALL    LCD3_SEND_NIBBLE
    CALL    DELAY_100US
    MOVLW   0x28
    MOVWF   LCD_DATA
    CALL    LCD3_SEND_CMD
    MOVLW   0x0C
    MOVWF   LCD_DATA
    CALL    LCD3_SEND_CMD
    MOVLW   0x01
    MOVWF   LCD_DATA
    CALL    LCD3_SEND_CMD
    MOVLW   0x06
    MOVWF   LCD_DATA
    CALL    LCD3_SEND_CMD
    RETURN

LCD3_LINE1:
    MOVLW   0x80
    MOVWF   LCD_DATA
    CALL    LCD3_SEND_CMD
    RETURN
LCD3_LINE2:
    MOVLW   0xC0
    MOVWF   LCD_DATA
    CALL    LCD3_SEND_CMD
    RETURN

;=============================================================================
; UART RECEIVE
;=============================================================================

; Non-blocking single byte read. W=1 if got byte, W=0 if nothing
UART_READ_BYTE:
    BTFSS   PIR1, RCIF
    RETLW   .0
    BTFSC   RCSTA, OERR
    GOTO    UART_FIX_OERR
    BTFSC   RCSTA, FERR
    GOTO    UART_FIX_FERR
    MOVF    RCREG, W
    MOVWF   UART_RX_BYTE
    RETLW   .1

UART_FIX_OERR:
    BCF     RCSTA, CREN
    BSF     RCSTA, CREN
    MOVF    RCREG, W
    MOVF    RCREG, W
    RETLW   .0

UART_FIX_FERR:
    MOVF    RCREG, W
    RETLW   .0

;-----------------------------------------------------------------------------
; UART_RECEIVE_PACKET - Blocking receive of complete 4-byte packet
; Reads [0xAA] [E1] [E2] [E3] all at once before returning
; Sets UART_PACKET_READY=1 on success, 0 on timeout/fail
;-----------------------------------------------------------------------------
UART_RECEIVE_PACKET:
    CLRF    UART_PACKET_READY

    ; --- Wait for sync 0xAA ---
    CALL    UART_READ_BYTE
    SUBLW   .0
    BTFSC   STATUS, Z
    RETURN                          ; Nothing available
    MOVF    UART_RX_BYTE, W
    SUBLW   UART_SYNC
    BTFSS   STATUS, Z
    RETURN                          ; Not sync byte

    ; --- Blocking wait for Elev1 ---
    MOVLW   D'250'
    MOVWF   UART_TIMEOUT
UART_W1:
    CALL    UART_READ_BYTE
    SUBLW   .0
    BTFSS   STATUS, Z
    GOTO    UART_G1
    DECFSZ  UART_TIMEOUT, F
    GOTO    UART_W1
    RETURN                          ; Timeout
UART_G1:
    MOVF    UART_RX_BYTE, W
    MOVWF   ELEV1_DATA

    ; --- Blocking wait for Elev2 ---
    MOVLW   D'250'
    MOVWF   UART_TIMEOUT
UART_W2:
    CALL    UART_READ_BYTE
    SUBLW   .0
    BTFSS   STATUS, Z
    GOTO    UART_G2
    DECFSZ  UART_TIMEOUT, F
    GOTO    UART_W2
    RETURN
UART_G2:
    MOVF    UART_RX_BYTE, W
    MOVWF   ELEV2_DATA

    ; --- Blocking wait for Elev3 ---
    MOVLW   D'250'
    MOVWF   UART_TIMEOUT
UART_W3:
    CALL    UART_READ_BYTE
    SUBLW   .0
    BTFSS   STATUS, Z
    GOTO    UART_G3
    DECFSZ  UART_TIMEOUT, F
    GOTO    UART_W3
    RETURN
UART_G3:
    MOVF    UART_RX_BYTE, W
    MOVWF   ELEV3_DATA

    ; Success!
    MOVLW   .1
    MOVWF   UART_PACKET_READY
    RETURN

;=============================================================================
; GET_STATE_CHAR - Returns character from state string
; Input: W = char index, CURRENT_STATE = state number
; Output: W = character (uses GOTO to string table in page 0)
;
; IMPORTANT: String tables are in page 0. We must set PCLATH=0
; before jumping to them.
;=============================================================================
GET_STATE_CHAR:
    MOVWF   TEMP
    
    MOVF    CURRENT_STATE, W
    SUBLW   ST_IDLE
    BTFSC   STATUS, Z
    GOTO    GSC_0
    MOVF    CURRENT_STATE, W
    SUBLW   ST_MOVING_UP
    BTFSC   STATUS, Z
    GOTO    GSC_1
    MOVF    CURRENT_STATE, W
    SUBLW   ST_MOVING_DOWN
    BTFSC   STATUS, Z
    GOTO    GSC_2
    MOVF    CURRENT_STATE, W
    SUBLW   ST_ARRIVED
    BTFSC   STATUS, Z
    GOTO    GSC_3
    MOVF    CURRENT_STATE, W
    SUBLW   ST_BUZZER
    BTFSC   STATUS, Z
    GOTO    GSC_4
    MOVF    CURRENT_STATE, W
    SUBLW   ST_DOOR_OPENING
    BTFSC   STATUS, Z
    GOTO    GSC_5
    MOVF    CURRENT_STATE, W
    SUBLW   ST_DOOR_OPEN_WAIT
    BTFSC   STATUS, Z
    GOTO    GSC_6
    MOVF    CURRENT_STATE, W
    SUBLW   ST_DOOR_CLOSING
    BTFSC   STATUS, Z
    GOTO    GSC_7
    GOTO    GSC_0                   ; Default = idle

GSC_0:
    MOVF    TEMP, W
    CLRF    PCLATH                  ; Page 0 for string table
    CALL    STR_IDLE
    RETURN
GSC_1:
    MOVF    TEMP, W
    CLRF    PCLATH
    CALL    STR_MOVING_UP
    RETURN
GSC_2:
    MOVF    TEMP, W
    CLRF    PCLATH
    CALL    STR_MOVING_DOWN
    RETURN
GSC_3:
    MOVF    TEMP, W
    CLRF    PCLATH
    CALL    STR_ARRIVED
    RETURN
GSC_4:
    MOVF    TEMP, W
    CLRF    PCLATH
    CALL    STR_BUZZER
    RETURN
GSC_5:
    MOVF    TEMP, W
    CLRF    PCLATH
    CALL    STR_DOOR_OPENING
    RETURN
GSC_6:
    MOVF    TEMP, W
    CLRF    PCLATH
    CALL    STR_DOOR_OPEN
    RETURN
GSC_7:
    MOVF    TEMP, W
    CLRF    PCLATH
    CALL    STR_DOOR_CLOSING
    RETURN

;=============================================================================
; GET_FLOOR_CHAR
;=============================================================================
GET_FLOOR_CHAR:
    MOVWF   TEMP
    MOVF    CURRENT_FLOOR, W
    SUBLW   .0
    BTFSC   STATUS, Z
    GOTO    GFC_0
    MOVF    CURRENT_FLOOR, W
    SUBLW   .1
    BTFSC   STATUS, Z
    GOTO    GFC_1
    GOTO    GFC_2

GFC_0:
    MOVF    TEMP, W
    CLRF    PCLATH
    CALL    STR_FLOOR_0
    RETURN
GFC_1:
    MOVF    TEMP, W
    CLRF    PCLATH
    CALL    STR_FLOOR_1
    RETURN
GFC_2:
    MOVF    TEMP, W
    CLRF    PCLATH
    CALL    STR_FLOOR_2
    RETURN

;=============================================================================
; WRITE STATE/FLOOR STRINGS TO EACH LCD
;=============================================================================

WRITE_STATE_LCD1:
    CLRF    TABLE_INDEX
WST1:
    MOVF    TABLE_INDEX, W
    CALL    GET_STATE_CHAR
    MOVWF   CHAR_TEMP
    MOVF    CHAR_TEMP, F
    BTFSC   STATUS, Z
    RETURN
    MOVWF   LCD_DATA
    CALL    LCD1_SEND_CHAR
    INCF    TABLE_INDEX, F
    GOTO    WST1

WRITE_STATE_LCD2:
    CLRF    TABLE_INDEX
WST2:
    MOVF    TABLE_INDEX, W
    CALL    GET_STATE_CHAR
    MOVWF   CHAR_TEMP
    MOVF    CHAR_TEMP, F
    BTFSC   STATUS, Z
    RETURN
    MOVWF   LCD_DATA
    CALL    LCD2_SEND_CHAR
    INCF    TABLE_INDEX, F
    GOTO    WST2

WRITE_STATE_LCD3:
    CLRF    TABLE_INDEX
WST3:
    MOVF    TABLE_INDEX, W
    CALL    GET_STATE_CHAR
    MOVWF   CHAR_TEMP
    MOVF    CHAR_TEMP, F
    BTFSC   STATUS, Z
    RETURN
    MOVWF   LCD_DATA
    CALL    LCD3_SEND_CHAR
    INCF    TABLE_INDEX, F
    GOTO    WST3

WRITE_FLOOR_LCD1:
    CLRF    TABLE_INDEX
WFL1:
    MOVF    TABLE_INDEX, W
    CALL    GET_FLOOR_CHAR
    MOVWF   CHAR_TEMP
    MOVF    CHAR_TEMP, F
    BTFSC   STATUS, Z
    RETURN
    MOVWF   LCD_DATA
    CALL    LCD1_SEND_CHAR
    INCF    TABLE_INDEX, F
    GOTO    WFL1

WRITE_FLOOR_LCD2:
    CLRF    TABLE_INDEX
WFL2:
    MOVF    TABLE_INDEX, W
    CALL    GET_FLOOR_CHAR
    MOVWF   CHAR_TEMP
    MOVF    CHAR_TEMP, F
    BTFSC   STATUS, Z
    RETURN
    MOVWF   LCD_DATA
    CALL    LCD2_SEND_CHAR
    INCF    TABLE_INDEX, F
    GOTO    WFL2

WRITE_FLOOR_LCD3:
    CLRF    TABLE_INDEX
WFL3:
    MOVF    TABLE_INDEX, W
    CALL    GET_FLOOR_CHAR
    MOVWF   CHAR_TEMP
    MOVF    CHAR_TEMP, F
    BTFSC   STATUS, Z
    RETURN
    MOVWF   LCD_DATA
    CALL    LCD3_SEND_CHAR
    INCF    TABLE_INDEX, F
    GOTO    WFL3

;=============================================================================
; UPDATE LCD FUNCTIONS
;=============================================================================

UPDATE_LCD1:
    SWAPF   ELEV1_DATA, W
    ANDLW   0x0F
    MOVWF   CURRENT_STATE
    MOVF    ELEV1_DATA, W
    ANDLW   0x0F
    MOVWF   CURRENT_FLOOR
    CALL    LCD1_LINE1
    CALL    WRITE_STATE_LCD1
    CALL    LCD1_LINE2
    CALL    WRITE_FLOOR_LCD1
    RETURN

UPDATE_LCD2:
    SWAPF   ELEV2_DATA, W
    ANDLW   0x0F
    MOVWF   CURRENT_STATE
    MOVF    ELEV2_DATA, W
    ANDLW   0x0F
    MOVWF   CURRENT_FLOOR
    CALL    LCD2_LINE1
    CALL    WRITE_STATE_LCD2
    CALL    LCD2_LINE2
    CALL    WRITE_FLOOR_LCD2
    RETURN

UPDATE_LCD3:
    SWAPF   ELEV3_DATA, W
    ANDLW   0x0F
    MOVWF   CURRENT_STATE
    MOVF    ELEV3_DATA, W
    ANDLW   0x0F
    MOVWF   CURRENT_FLOOR
    CALL    LCD3_LINE1
    CALL    WRITE_STATE_LCD3
    CALL    LCD3_LINE2
    CALL    WRITE_FLOOR_LCD3
    RETURN

; "Waiting Link.." writers
WRITE_NODATA_LCD1:
    CLRF    TABLE_INDEX
WND1:
    MOVF    TABLE_INDEX, W
    CLRF    PCLATH
    CALL    STR_NO_DATA
    MOVWF   CHAR_TEMP
    MOVF    CHAR_TEMP, F
    BTFSC   STATUS, Z
    RETURN
    MOVWF   LCD_DATA
    CALL    LCD1_SEND_CHAR
    INCF    TABLE_INDEX, F
    GOTO    WND1

WRITE_NODATA_LCD2:
    CLRF    TABLE_INDEX
WND2:
    MOVF    TABLE_INDEX, W
    CLRF    PCLATH
    CALL    STR_NO_DATA
    MOVWF   CHAR_TEMP
    MOVF    CHAR_TEMP, F
    BTFSC   STATUS, Z
    RETURN
    MOVWF   LCD_DATA
    CALL    LCD2_SEND_CHAR
    INCF    TABLE_INDEX, F
    GOTO    WND2

WRITE_NODATA_LCD3:
    CLRF    TABLE_INDEX
WND3:
    MOVF    TABLE_INDEX, W
    CLRF    PCLATH
    CALL    STR_NO_DATA
    MOVWF   CHAR_TEMP
    MOVF    CHAR_TEMP, F
    BTFSC   STATUS, Z
    RETURN
    MOVWF   LCD_DATA
    CALL    LCD3_SEND_CHAR
    INCF    TABLE_INDEX, F
    GOTO    WND3

;=============================================================================
;                           MAIN PROGRAM
;=============================================================================
MAIN:
    BSF     STATUS, RP0

    MOVLW   0x07
    MOVWF   ADCON1              ; All pins digital

    ; RB0-RB3 inputs (buttons), RB4 input (unused), RB5-RB7 outputs (LCD1)
    MOVLW   B'00011111'
    MOVWF   TRISB

    ; Enable weak pull-ups on PORTB (for buttons)
    BCF     OPTION_REG, 7

    ; RA0,RA1=data out, RA2=enable out, RA3=LCD2_D5 out, RA4,RA5=input
    MOVLW   B'00110000'             ; RA0-RA3=output, RA4-RA5=input
    MOVWF   TRISA

    MOVLW   B'10000000'             ; RC7=input (UART RX)
    MOVWF   TRISC

    CLRF    TRISD

    MOVLW   UART_BAUD_VAL
    MOVWF   SPBRG
    MOVLW   B'00000100'             ; BRGH=1
    MOVWF   TXSTA

    BCF     STATUS, RP0

    MOVLW   B'10010000'             ; SPEN=1, CREN=1
    MOVWF   RCSTA

    CLRF    PORTB_SHADOW
    MOVF    PORTB_SHADOW, W
    MOVWF   PORTB
    CLRF    PORTC
    CLRF    PORTD
    
    ; Clear data outputs (RA0,RA1=data, RA2=enable LOW)
    BCF     PORTA, 0
    BCF     PORTA, 1
    BCF     PORTA, 2

    MOVLW   0xFF
    MOVWF   ELEV1_DATA
    MOVWF   ELEV2_DATA
    MOVWF   ELEV3_DATA
    MOVWF   ELEV1_DATA_PREV
    MOVWF   ELEV2_DATA_PREV
    MOVWF   ELEV3_DATA_PREV

    CLRF    UART_PACKET_READY
    CLRF    UART_RX_STATE
    
    ; Init button variables
    MOVLW   0x0F                    ; All buttons released (active LOW, read HIGH)
    MOVWF   BTN_PREVIOUS
    CLRF    BTN_PRESSED
    CLRF    ENABLE_TIMER

    CALL    LCD1_INIT
    CALL    LCD2_INIT
    CALL    LCD3_INIT

    ; Show "Waiting Link.." on all LCDs
    CALL    LCD1_LINE1
    CALL    WRITE_NODATA_LCD1
    CALL    LCD1_LINE2
    CALL    WRITE_NODATA_LCD1
    CALL    LCD2_LINE1
    CALL    WRITE_NODATA_LCD2
    CALL    LCD2_LINE2
    CALL    WRITE_NODATA_LCD2
    CALL    LCD3_LINE1
    CALL    WRITE_NODATA_LCD3
    CALL    LCD3_LINE2
    CALL    WRITE_NODATA_LCD3

;=============================================================================
;                           MAIN LOOP
;=============================================================================
MAIN_LOOP:
    ; Step 1: Non-blocking UART - reads at most 1 byte per loop
    CALL    UART_RECEIVE_PACKET
    
    ; Step 2: If full packet received, update ONLY first changed LCD
    ;         (one LCD per loop = faster, no stacking delays)
    MOVF    UART_PACKET_READY, F
    BTFSC   STATUS, Z
    GOTO    ML_BUTTONS              ; No packet, check buttons
    
    ; Check LCD1
    MOVF    ELEV1_DATA, W
    SUBWF   ELEV1_DATA_PREV, W
    BTFSS   STATUS, Z
    GOTO    ML_DO_LCD1
    
    ; Check LCD2
    MOVF    ELEV2_DATA, W
    SUBWF   ELEV2_DATA_PREV, W
    BTFSS   STATUS, Z
    GOTO    ML_DO_LCD2
    
    ; Check LCD3
    MOVF    ELEV3_DATA, W
    SUBWF   ELEV3_DATA_PREV, W
    BTFSS   STATUS, Z
    GOTO    ML_DO_LCD3
    
    GOTO    ML_BUTTONS              ; Nothing changed

ML_DO_LCD1:
    MOVF    ELEV1_DATA, W
    MOVWF   ELEV1_DATA_PREV
    CALL    UPDATE_LCD1
    GOTO    ML_BUTTONS

ML_DO_LCD2:
    MOVF    ELEV2_DATA, W
    MOVWF   ELEV2_DATA_PREV
    CALL    UPDATE_LCD2
    GOTO    ML_BUTTONS

ML_DO_LCD3:
    MOVF    ELEV3_DATA, W
    MOVWF   ELEV3_DATA_PREV
    CALL    UPDATE_LCD3

    ; Step 3: Process floor call buttons
ML_BUTTONS:
    CALL    PROCESS_FLOOR_BUTTONS
    
    ; Step 4: Manage enable pulse
    CALL    MANAGE_ENABLE_PULSE

    GOTO    MAIN_LOOP

;=============================================================================
; FLOOR CALL BUTTON PROCESSING
;=============================================================================

;-----------------------------------------------------------------------------
; PROCESS_FLOOR_BUTTONS - Read RB0-RB3, debounce, encode, pulse enable
; Buttons are active LOW (pressed=0, released=1)
;-----------------------------------------------------------------------------
PROCESS_FLOOR_BUTTONS:
    ; Read buttons (RB0-RB3 only)
    MOVF    PORTB, W
    ANDLW   0x0F
    MOVWF   BTN_CURRENT
    
    ; Detect falling edges (was HIGH, now LOW = newly pressed)
    COMF    BTN_CURRENT, W          ; Invert: pressed=1
    ANDWF   BTN_PREVIOUS, W         ; AND with prev (was released=1)
    ANDLW   0x0F
    MOVWF   BTN_PRESSED
    
    ; Save current as previous
    MOVF    BTN_CURRENT, W
    MOVWF   BTN_PREVIOUS
    
    ; Any button pressed?
    MOVF    BTN_PRESSED, F
    BTFSC   STATUS, Z
    RETURN                          ; No button pressed
    
    ; Don't send if enable is still HIGH from last press
    MOVF    ENABLE_TIMER, F
    BTFSS   STATUS, Z
    RETURN                          ; Still pulsing, ignore
    
    ; --- RB0: Patient/Visitor UP -> data = 00 ---
    BTFSC   BTN_PRESSED, 0
    GOTO    BTN_PV_UP
    
    ; --- RB1: Patient/Visitor DOWN -> data = 01 ---
    BTFSC   BTN_PRESSED, 1
    GOTO    BTN_PV_DOWN
    
    ; --- RB2: Hospital Personnel UP -> data = 10 ---
    BTFSC   BTN_PRESSED, 2
    GOTO    BTN_HP_UP
    
    ; --- RB3: Hospital Personnel DOWN -> data = 11 ---
    BTFSC   BTN_PRESSED, 3
    GOTO    BTN_HP_DOWN
    
    RETURN

BTN_PV_UP:
    ; Data = 00
    BCF     PORTA, 0                ; Bit 0 = 0
    BCF     PORTA, 1                ; Bit 1 = 0
    GOTO    BTN_SEND_ENABLE

BTN_PV_DOWN:
    ; Data = 01
    BSF     PORTA, 0                ; Bit 0 = 1
    BCF     PORTA, 1                ; Bit 1 = 0
    GOTO    BTN_SEND_ENABLE

BTN_HP_UP:
    ; Data = 10
    BCF     PORTA, 0                ; Bit 0 = 0
    BSF     PORTA, 1                ; Bit 1 = 1
    GOTO    BTN_SEND_ENABLE

BTN_HP_DOWN:
    ; Data = 11
    BSF     PORTA, 0                ; Bit 0 = 1
    BSF     PORTA, 1                ; Bit 1 = 1
    GOTO    BTN_SEND_ENABLE

BTN_SEND_ENABLE:
    ; Pulse Enable HIGH
    BSF     PORTA, 2                ; Enable = HIGH
    ; Hold enable HIGH long enough for master to see it (~50ms)
    ; Master loop is ~20ms, so we need at least 30-50ms
    CALL    DELAY_50MS
    ; Also set timer for additional hold across loops
    MOVLW   D'250'                  ; Extra hold ~250 slave loops
    MOVWF   ENABLE_TIMER
    RETURN

;-----------------------------------------------------------------------------
; MANAGE_ENABLE_PULSE - Count down, bring enable LOW when done
;-----------------------------------------------------------------------------
MANAGE_ENABLE_PULSE:
    MOVF    ENABLE_TIMER, F
    BTFSC   STATUS, Z
    RETURN                          ; Not pulsing
    DECFSZ  ENABLE_TIMER, F
    RETURN                          ; Still counting
    ; Timer expired - bring enable LOW
    BCF     PORTA, 2                ; Enable = LOW
    RETURN

;=============================================================================
    END
;=============================================================================