;**********************************************************************
;                                                                     *
;    Filename:	    pwm3.asm                                          *
;    Date:          16 Dec 1999                                       *
;    File Version:  2                                                 *
;                                                                     *
;    Author:        Chris White (whitecf@bcs.org.uk)                  *
;    Company:       Monitor Computing Services Ltd.                   *
;                                                                     *
;**********************************************************************
;                                                                     *
;    Copyright (C) 1999  Monitor Computing Services Ltd.              *
;                                                                     *
;    This program is free software; you can redistribute it and/or    *
;    modify it under the terms of the GNU General Public License      *
;    as published by the Free Software Foundation; either version 2   *
;    of the License, or any later version.                            *
;                                                                     *
;    This program is distributed in the hope that it will be useful,  *
;    but WITHOUT ANY WARRANTY; without even the implied warranty of   *
;    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the    *
;    GNU General Public License for more details.                     *
;                                                                     *
;    You should have received a copy of the GNU General Public        *
;    License (http://www.gnu.org/copyleft/gpl.html) along with this   *
;    program; if not, write to:                                       *
;       The Free Software Foundation Inc.,                            *
;       59 Temple Place - Suite 330,                                  *
;       Boston, MA  02111-1307,                                       *
;       USA.                                                          *
;                                                                     *
;**********************************************************************
;                                                                     *
;    Notes: EMF sampling PWM modulation motor speed control program   *
;           utilising BOD monitor interface via full duplex serial    *
;           @ 4K8 baud, 1 start bit, 8 data bits, no parity,          *
;             1 stop bit                                              *
;                                                                     *
;           'Up' interface, asynchronous serial @ 4K8 baud            *
;           Port B 0 - Rx, 1 - Tx                                     *
;                                                                     *
;**********************************************************************


	list      p=16C84

#include <c:\mplab\inc\p16C84.inc>

	__CONFIG   _CP_OFF & _WDT_OFF & _PWRTE_ON & _XT_OSC

; '__CONFIG' directive is used to embed configuration data within .asm file.
; The lables following the directive are located in the respective .inc file.
; See respective data sheet for additional information on configuration word.


;**********************************************************************
; Include and configuration directives                                *
;**********************************************************************

#include <\dev\projects\picsrl\asyn_srl.inc>
#include <\dev\projects\bodnet\pic\bodlink\bod_link.inc>


;**********************************************************************
; Constant definitions                                                *
;**********************************************************************

PORTASTATUS   EQU     B'00000000' ; Initial port status, all bits set as output
PORTBSTATUS   EQU     B'00000000' ; Initial port status, all bits set as output

RTCCINT       EQU     158         ; 1Mhz / 100 (adjusted for RTCC write inhibit) = 10Khz

INT5KBIT      EQU     2           ; Interrupts per serial bit @ 5K baud (approximately 4K8)
INT5KINI      EQU     3           ; Interrupts per initial Rx serial bit @ 5K (start bit)

INTMILLI      EQU     10          ; Interrupts per millisecond

CLKPORT       EQU     PORTA       ; Clock tick output port
CLKBIT        EQU     4           ; Clock tick output on Port A bit 4

; 'Up' interface constants
RXUFLAG       EQU     0           ; 'Up' receive byte buffer 'loaded' status bit
RXUERR        EQU     1           ; 'Up' receive error status bit
RXUBREAK      EQU     2           ; 'Up' received 'break' status bit
TXUFLAG       EQU     3           ; 'Up' transmit byte buffer 'clear' status bit
TXUTRIS       EQU     TRISB       ; 'Up' side Tx port direction register
TXUPORT       EQU     PORTB       ; 'Up' side Tx port data register
TXUBIT        EQU     1           ; Tx on Port B bit 1
RXUTRIS       EQU     TRISB       ; 'Up' side Rx port direction register
RXUPORT       EQU     PORTB       ; 'Up' side Rx port data register
RXUBIT        EQU     0           ; Rx on Port B bit 1


;**********************************************************************
; Variable definitions                                                *
;**********************************************************************

		CBLOCK  0x0C

; Status and accumulator storage registers
pclath_isr    ; PCLATH register store during ISR
w_isr         ; 'w' register, accumulator, store during ISR
status_isr    ; status register store during ISR


; Interface registers
serStatus     ; Serial I/F status flags

; 'Up' side interface registers
serURxTmr	; Interrupt counter for serial bit timing
serURxReg	; Data shift register
serURxByt	; Data byte buffer
serURxBitCnt	; Bit down counter
serUTxTmr	; Interrupt counter for serial bit timing
serUTxReg	; Data shift register
serUTxByt	; Data byte buffer
serUTxBitCnt	; Bit down counter

		ENDC


;**********************************************************************
; EEPROM initialisation                                               *
;**********************************************************************

		ORG     0x2100            ; EEPROM data area

 

;**********************************************************************
; Reset vector                                                        *
;**********************************************************************

		ORG     0x000             ; Processor reset vector
  		goto    Main              ; Jump to beginning of program


;**********************************************************************
; Interrupt vector                                                    *
;**********************************************************************

		ORG     0x004             ; Interrupt vector location
 		goto    BeginISR          ; Jump to interrupt service routine


;**********************************************************************
; Link and interface routine macro invocations                        *
;**********************************************************************

EnableRxU	EnableRx  RXUTRIS, RXUPORT, RXUBIT
		return


InitRxU		InitRx  serURxTmr, serStatus, RXUFLAG, RXUERR, RXUBREAK
		return


SrvcRxU		ServiceRx serURxTmr, RXUPORT, RXUBIT, serURxBitCnt, INT5KINI, serStatus, RXUERR, RXUBREAK, serURxReg, serURxByt, RXUFLAG, INT5KBIT


EnableTxU	EnableTx  TXUTRIS, TXUPORT, TXUBIT
		return


InitTxU		InitTx  serUTxTmr, serStatus, TXUFLAG
		return


SrvcTxU		ServiceTx serUTxTmr, serStatus, serUTxByt, serUTxReg, TXUFLAG, serUTxBitCnt, INT5KBIT, TXUPORT, TXUBIT, 0, 0


LinkMRx
SerURx		SerialRx serStatus, RXUFLAG, serURxByt


LinkMTx
SerUTx		SerialTx serStatus, TXUFLAG, serUTxByt


;**********************************************************************
; Monitor code                                                        *
;**********************************************************************

#define GOTUSERBANNER
#include <\dev\projects\picmntr\pic\bod_mntr.inc>


;**********************************************************************
; Interrupt service routine (ISR) code                                *
;**********************************************************************

BeginISR	movwf   w_isr             ; Save off current W register contents
		movf	STATUS,W          ; Move status register into W register
		movwf	status_isr        ; save off contents of STATUS register
		movf	PCLATH,W          ; Move PCLATH register into W register
		movwf	pclath_isr        ; save off contents of PCLATH register

		btfss   INTCON,T0IF       ; Skip if RTCC interrupt flag is set ...
		goto    EndISR            ; ... otherwise jump to end of service routine

		BANKSEL TMR0              ; Ensure register page 0 is selected
#ifdef CLKPORT
		bcf     CLKPORT,CLKBIT    ; Set clock output low
#endif
		bcf     INTCON,T0IF       ; Clear the RTCC interrupt bitflag

		movlw   RTCCINT
		addwf   TMR0,F            ; Reload RTCC

		call    SrvcRxU           ; Perform up interface Rx service
		call    SrvcTxU           ; Perform up interface Tx service

		MonitorISR

#ifdef CLKPORT
		bsf     CLKPORT,CLKBIT    ; Set clock output high
#endif

EndISR		movf    pclath_isr,W      ; Retrieve copy of PCLATH register
		movwf	PCLATH            ; Restore pre-isr PCLATH register contents
		movf    status_isr,W      ; Retrieve copy of STATUS register
		movwf	STATUS            ; Restore pre-isr STATUS register contents
		swapf   w_isr,F
		swapf   w_isr,W           ; Restore pre-isr W register contents

		retfie                    ; Return from interrupt


;**********************************************************************
; Main program code                                                   *
;**********************************************************************

Main		clrf    PORTA             ; Clear I/O ports
		clrf    PORTB

		BANKSEL OPTION_REG        ; Select register page 1

		movlw   PORTASTATUS       ; Program I/O port bit directions
		movwf   TRISA
		movlw   PORTBSTATUS
		movwf   TRISB

		clrf    OPTION_REG
		bsf     OPTION_REG,NOT_RBPU
		bsf     OPTION_REG,INTEDG
		bsf     OPTION_REG,PSA

		BANKSEL TMR0              ; Select register page 0

		movlw   PORTASTATUS       ; For Port A need to write one to each bit ...
		movwf   PORTA             ; ... being used for input

		; Initialise variables

		; Initialise serial link
		SerInit    serStatus, serUTxTmr, serUTxReg, serUTxByt, serUTxBitCnt, serURxTmr, serURxReg, serURxByt, serURxBitCnt
		call    EnableRxU
		call    InitRxU
		call    EnableTxU
		call    InitTxU

		; Perform user code initialisation
		call    UserInit

		; Initialise interrupts
		movlw   RTCCINT
		movwf   TMR0              ; Load RTCC
		clrf    INTCON
		bsf	INTCON,T0IE       ; Enable RTCC interrupts
		bsf	INTCON,GIE        ; Enable interrupts


		goto    MonitorMain       ; Run monitor program


;**********************************************************************
; User constants                                                      *
;**********************************************************************

PULSETRIS       EQU    TRISB
PULSEPORT       EQU    PORTB
PULSEBIT	EQU    3
TRACKBIT        EQU    4
REFBIT          EQU    5
PWMBIT          EQU    6
INHIBBIT        EQU    7
SETTLETIME      EQU    15
SAMPLEERRTIME   EQU    20
READERRTIME     EQU    21
ACPWMBASE	EQU    0x60
DCPWMBASE	EQU    0x10


;**********************************************************************
; User variables                                                      *
;**********************************************************************

		CBLOCK

demandSpeed
refPwmAcc
refPwmDuty
acPwmScale
acPwmAcc
acPwmDuty
dcPwmAcc
dcPwmDuty
dcPwmBoost
trackTimer
speedError


		ENDC

;**********************************************************************
; User code                                                           *
;**********************************************************************

SampleError
ReadError
		return


;**********************************************************************
; Banner display code                                                 *
;**********************************************************************

UserBanner	movlw   crCode
		call    TxLoop
		movlw   lfCode
		call    TxLoop
		movlw   'P'
		call    TxLoop
		movlw   'W'
		call    TxLoop
		movlw   'M'
		call    TxLoop
		movlw   ' ' 
		call    TxLoop
		movlw   '3'
		call    TxLoop
		movlw   crCode
		call    TxLoop
		movlw   lfCode
		call    TxLoop
		movlw   lfCode

TxLoop		movwf   FSR               ; Copy W to FSR, for sending
LoopTx		call    LinkMTx           ; Try to send data
		btfss   STATUS,Z          ; Skip if data sent ...
		goto    LoopTx            ; ... otherwise keep trying to send

		return


UserInit	; User initialisation code

		call    Shutdown
		BANKSEL OPTION_REG
		bsf     PULSETRIS,PULSEBIT ; Set direction of 'use pulse' input bit
		bcf     PULSETRIS,TRACKBIT ; Set direction of 'track' output bit
		bcf     PULSETRIS,REFBIT   ; Set direction of dc reference output bit
		bcf     PULSETRIS,INHIBBIT ; Set direction of AC pulse inhibit output bit
		bcf     PULSETRIS,PWMBIT   ; Set direction of DC pulse output bit
		BANKSEL TMR0

		return


UserInt		; User interrupt code

		movf    refPwmDuty,W
		addwf   refPwmAcc,F
		btfss   STATUS,C
		bcf     PULSEPORT,REFBIT
		btfsc   STATUS,C
		bsf     PULSEPORT,REFBIT

		movf    dcPwmDuty,W
		addwf   dcPwmAcc,F
		btfss   STATUS,C
		bcf     PULSEPORT,PWMBIT
		btfsc   STATUS,C
		bsf     PULSEPORT,PWMBIT

		incfsz  trackTimer,W
		movwf   trackTimer

		btfss   PULSEPORT,INHIBBIT
		clrf    trackTimer

		movf    trackTimer,W
		btfsc   STATUS,Z
		bsf     PULSEPORT,TRACKBIT

		xorlw   SETTLETIME
		btfsc   STATUS,Z
		bcf     PULSEPORT,TRACKBIT

		movf    trackTimer,W
		xorlw   SAMPLEERRTIME
		btfsc   STATUS,Z
		call    SampleError

		movf    trackTimer,W
		xorlw   READERRTIME
		btfsc   STATUS,Z
		call    ReadError

		incfsz  acPwmScale,F
		return

		movf    acPwmDuty,W
		movwf   acPwmScale

		addwf   acPwmAcc,F
		btfss   STATUS,C
		bsf     PULSEPORT,INHIBBIT
		btfsc   STATUS,C
		bcf     PULSEPORT,INHIBBIT

		return


UserMain	; User main loop code

		movf    demandSpeed,W
		btfsc   STATUS,Z
		goto    Shutdown

		movwf   refPwmDuty

		clrf    dcPwmBoost

		btfsc   PULSEPORT,PULSEBIT
		goto    UsePulse

		clrf    acPwmScale
		clrf    acPwmAcc
		clrf    acPwmDuty
		bcf     PULSEPORT,INHIBBIT ; Clear AC pulse inhibit output bit
		goto    UseDC

UsePulse	movlw   ACPWMBASE
		addwf   demandSpeed,W
		btfsc   STATUS,C
		movlw   0xFF
		movwf   acPwmDuty

		movf    speedError,W
		movwf   dcPwmBoost

		movlw   DCPWMBASE
		subwf   demandSpeed,W
		movlw   DCPWMBASE
		btfsc   STATUS,C
UseDC		movf    demandSpeed,W
		addwf   dcPwmBoost,W
		btfsc   STATUS,C
		movlw   0xFF
		movwf   dcPwmDuty

		return

Shutdown	clrf    refPwmAcc
		clrf    refPwmDuty
		clrf    acPwmScale
		clrf    acPwmAcc
		clrf    acPwmDuty
		clrf    dcPwmAcc
		clrf    dcPwmDuty
		clrf    dcPwmBoost
		clrf    demandSpeed
		clrf    trackTimer
		clrf    speedError

		bcf     PULSEPORT,TRACKBIT ; Clear 'track' output bit
		bcf     PULSEPORT,REFBIT   ; Clear dc reference output bit
		bsf     PULSEPORT,INHIBBIT ; Set AC pulse inhibit output bit
		bcf     PULSEPORT,PWMBIT   ; Clear DC pulse output bit

		return



		end                       ; directive 'end of program'

