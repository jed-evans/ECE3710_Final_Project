

#include "ti_msp_dl_config.h"
#include "ti/devices/msp/msp.h"
#include "ti/devices/msp/m0p/mspm0l130x.h"

//*******************************************************
//UART related variables and functions
#define UART_BUFFER_SIZE 4
volatile uint8_t UART_BUFFER_RX[UART_BUFFER_SIZE];
volatile uint8_t RX_COUNTER = 0;
volatile uint8_t UART_RESET_RECEIVED = 0;
void uartConfig(void);


//*******************************************************
//I2C related variables and functions
#define BufferSize_I2C0 8
#define I2C_PACKET_MAX_SIZE (16U)
volatile uint8_t  gTxPacket[I2C_PACKET_MAX_SIZE] = {0};
volatile uint32_t gTxLen = 0;
volatile uint32_t gTxCount = 0;

volatile uint8_t  gRxPacket[I2C_PACKET_MAX_SIZE] = {0};
volatile uint32_t gRxLen = I2C_PACKET_MAX_SIZE;
volatile uint32_t gRxCount = 0;
volatile uint8_t  gDataRx = 0;
volatile uint8_t  gStopFlag = 0;
volatile uint8_t  gRxReadyFlag = 0;
void i2cConfig(void);

//Used in main function
static void updateTxPacket(uint8_t *data, uint32_t len)
{
    uint32_t i = 0;
    uint32_t count = 0;

    if(len > I2C_PACKET_MAX_SIZE){
        count = len;
    }
    else{
        count = I2C_PACKET_MAX_SIZE;
    }

    NVIC_DisableIRQ(I2C0_INT_IRQn);
    for (i = 0; i < count; i++) {
        gTxPacket[i] = data[i];
    }
    if(count > 0){

        gTxLen = count;
    }
    else{
        gTxLen = 1;
    }

    gTxCount = 0;
    NVIC_EnableIRQ(I2C0_INT_IRQn);
}

//Data to send to controller
static void loadNextTargetTxByte(void)
{
    if (gTxCount < gTxLen) {
        I2C0->SLAVE.STXDATA = gTxPacket[gTxCount++];
    } else {
        I2C0->SLAVE.STXDATA = 0xFF;
    }
}

//Read data
static void popSingleTargetRxByte(void)
{
    if (((I2C0->SLAVE.SFIFOSR & I2C_SFIFOSR_RXFIFOCNT_MASK) >>
         I2C_SFIFOSR_RXFIFOCNT_OFS) > 0) {
        uint8_t byte = (uint8_t)(I2C0->SLAVE.SRXDATA & I2C_SRXDATA_VALUE_MASK);
        gDataRx = byte;
        if (gRxCount < I2C_PACKET_MAX_SIZE) {
            gRxPacket[gRxCount++] = byte;
        }
    }
}

//*******************************************************
//Watchdog monitoring functions and variables
volatile uint16_t current_capture = 0;
volatile uint16_t previous_capture = 0;

volatile uint16_t capture_difference = 0;

volatile uint8_t first_capture = 1;
volatile uint8_t signal_is_1hz = 0;
volatile uint8_t zero_rollovers = 0;
void inputCaptureConfig(void);

//*******************************************************
//RTC related functions and variables
volatile uint8_t RTC_is_in = 0;
void inputRTCconfig(void);



//*******************************************************
//Delay timer related functions and variables

volatile uint32_t tim0count = 0;

typedef struct {

    uint32_t start_time;
    uint8_t running;

} timer_t;

uint8_t delay_ms(timer_t *timer, uint32_t duration){

    uint32_t current_time = tim0count;

    if(!timer->running){

        timer->start_time = tim0count;
        timer->running = 1;
    }

    if(current_time - timer->start_time >= duration ) {

        timer->running = 0;
        return 1;
    }

    return 0;

}
void tim0config(void);

//******************************************************
//Internal watchdog related functions and variables
void wwdtConfig(void);

#define INTERNAL_WATCHDOG_PERIOD 500

//******************************************************
void gpioConfig(void);

//State machine
typedef enum {

    MONITOR_STATE,
    RESET_PI_STATE,
    LIFT_RESET_PI_STATE,
    WAIT_MONITOR,
    WAIT_I2C,
    CONFIRM_PI_REBOOT
} WATCHDOG_STATE_VAR;

volatile WATCHDOG_STATE_VAR WDOG_STATE = MONITOR_STATE;

//Move to next state and reset timer
static void next_state(WATCHDOG_STATE_VAR next_state, timer_t *t) {

    WDOG_STATE = next_state;

    if(t!= 0){
        t->running = 0;
        t->start_time = tim0count;
    }
}

int main(void)
{
    SYSCFG_DL_init();

    delay_cycles(100000);

    //Initialize all peripherals
    gpioConfig();
    uartConfig();
    inputCaptureConfig();
    i2cConfig();
    inputRTCconfig();
    tim0config();
    wwdtConfig();

    //Enable all interrupts
    __enable_irq();

    //Watchdog health data
    uint8_t watchdog_health[] = {0xAA};

    //Start timer for first loop for watchdog
    uint32_t watchdog_start = tim0count;

    //Set PENDING_RESET if RTC interrupt is received
    uint8_t PENDING_RESET = 0;

    //Timers to use in main
    timer_t stopwatch1 = {0};
    timer_t reset_timer = {0};

    //Indicates MCU is on
    GPIOA->DOUT31_0 |= (1UL << 6);

    while(1) {

    //If UART reset command is received
    if(UART_RESET_RECEIVED){

        //Turn LED off
        GPIOA->DOUTCLR31_0 |= (1UL << 6);
                  
        if(delay_ms(&reset_timer, 5000)){

        UART_RESET_RECEIVED = 0;
        PENDING_RESET = 0;
        delay_cycles(100);

        //Reboot watchdog MCU
        DL_SYSCTL_resetDevice(DL_SYSCTL_RESET_POR);
        }
    }

    //If RTC interrupt is recieved
    else if(RTC_is_in){
    
        PENDING_RESET = 1;
        next_state(WAIT_I2C, &stopwatch1);

        RTC_is_in = 0;

    }
    //Trip the watchdog
    else if(gRxPacket[0] == 7 && gRxPacket[3] == 7) {

        //Clear I2C Buffer
        for(int i = 0; i < BufferSize_I2C0; i++){

            gRxPacket[i] = 0;
        }

        GPIOA->DOUTCLR31_0 |= (1UL << 6);

        //Infinite Delay to trip watchdog
        while(1);

    }


        switch(WDOG_STATE) {

            case MONITOR_STATE: {

                //Have watchdog health ready to send
                updateTxPacket(watchdog_health, 1);

                //Heartbeat error
                if(!signal_is_1hz) {
                    
                    //Give time to check
                    if(delay_ms(&stopwatch1, 2000)) {

                    next_state(RESET_PI_STATE, &stopwatch1);
                    }
                }
                else {
                    
                    stopwatch1.running = 0;
                    WDOG_STATE = MONITOR_STATE;
                }

                
                break;

            }
            case RESET_PI_STATE: {
                
                //Assert Reset
                GPIOA->DOUT31_0 |= (1UL << 17);

                if(delay_ms(&stopwatch1, 5000)){

                    next_state(LIFT_RESET_PI_STATE, &stopwatch1);
                }
                else {
                    WDOG_STATE = RESET_PI_STATE;
                }

                break;

            }
            case LIFT_RESET_PI_STATE: {

                 //Clear Reset
                GPIOA->DOUTCLR31_0 |= (1UL << 17);

                if(delay_ms(&stopwatch1, 5000)){

                   // WDOG_STATE = WAIT_MONITOR;
                    next_state(WAIT_MONITOR, &stopwatch1);
                }
                else {
                    WDOG_STATE = LIFT_RESET_PI_STATE;
                }

                break;

            }

            case WAIT_MONITOR: {

                //Confirmation Received from Pi
                if((gRxPacket[1] == 2 && gRxPacket[3] == 4) || delay_ms(&stopwatch1, 10000)) {

                    //WDOG_STATE = MONITOR_STATE;

                    next_state(MONITOR_STATE, &stopwatch1);

                    //Clear I2C Buffer
                    for(int i = 0; i < BufferSize_I2C0; i++){

                        gRxPacket[i] = 0;
                    }

                    if(PENDING_RESET == 1){

                        UART_RESET_RECEIVED = 1;
                    }

                }
                else {

                    WDOG_STATE = WAIT_MONITOR;
                }


                break;
            }
            case WAIT_I2C: {

                //This is the state to wait for controller to confirm reboot at RTC interrupt
                if((gRxPacket[1] == 6 && gRxPacket[3] == 8) || delay_ms(&stopwatch1, 5000)) {

                   // WDOG_STATE = RESET_PI_STATE;
                   next_state(RESET_PI_STATE, &stopwatch1);

                    //Clear I2C Buffer
                    for(int i = 0; i < BufferSize_I2C0; i++){

                        gRxPacket[i] = 0;
                    }

                }

                break;
            }
            
            default: {
                WDOG_STATE = MONITOR_STATE;
                break;
            }
        }

        //Feed watchdog
        if((uint32_t)(tim0count - watchdog_start) >= INTERNAL_WATCHDOG_PERIOD) {

        watchdog_start = tim0count;
        WWDT0->WWDTCNTRST = 0x000000A7;
    }

    }
    
    //Safety loop
    while (1) {}
}
#ifdef __cplusplus
extern "C" {
#endif

//Capture input signal and measure frequency
void TIMG1_IRQHandler(void) {

   switch(TIMG1->CPU_INT.IIDX) {

    //Down-counter reaches 0
    case GPTIMER_CPU_INT_IIDX_STAT_Z: {

        if(zero_rollovers < 255) {

            zero_rollovers++;
        }

        if(zero_rollovers >= 1) {

            //If no signal is present to reach STAT_CCD0
            //The signal is assumed to be missing
            signal_is_1hz = 0;
            first_capture = 1;
        }


        break;
    }

    //Edge trigger interrupt
    case GPTIMER_CPU_INT_IIDX_STAT_CCD0: {

        //Current value at the time of the interrupt
        current_capture = (uint16_t)(TIMG1->COUNTERREGS.CC_01[0] & 0xFFFF);

        if(first_capture){

            previous_capture = current_capture;
            first_capture = 0;
            zero_rollovers = 0;
        }
        else {

                //Measure the difference in elapsed time
                capture_difference = (uint16_t)(previous_capture - current_capture);

                previous_capture = current_capture;

                //Arbitrary tolerance, will be changed in testing
                if((zero_rollovers == 0) && (capture_difference >= (20000 - 10000)) && (capture_difference <= (20000 + 10000))){

                    //Signal is 1Hz, so still good
                    signal_is_1hz = 1;
                }
                else {

                    //Signal is not 1Hz, not good
                    signal_is_1hz = 0;
                }

                zero_rollovers = 0;
        }

        break;

    }

    default: break;

   }
   
}


void UART1_IRQHandler(void) {

//If there is an odd number of 1's in the UART message, then the UART_RESET_RECEIVED variable will be set to 1
 static uint8_t reset_count = 0;

  switch (UART1->CPU_INT.IIDX) {
        case UART_CPU_INT_IIDX_STAT_RXIFG: {
            while((UART1->STAT & UART_STAT_RXFE_MASK) == 0) {
                
                uint8_t rx_byte = (uint8_t)(UART1->RXDATA & UART_RXDATA_DATA_MASK);
                if (RX_COUNTER < UART_BUFFER_SIZE) {
                    UART_BUFFER_RX[RX_COUNTER++] = rx_byte;

                    //Count number of 1's in the recieved message
                    if(rx_byte == 1){
                        reset_count++;
                    }
                }

                //Arbitrary determination of the rest command - will be changed in future development
                if(RX_COUNTER >= UART_BUFFER_SIZE){

                    RX_COUNTER = 0;
                    if((reset_count % 2) != 0) {

                        UART_RESET_RECEIVED = 1;
                        reset_count = 0;
                    }
                }

            }
            break;
        }
        default:
            break;
    }

    
}

void I2C0_IRQHandler(void)
{
    uint32_t iidx = I2C0->CPU_INT.IIDX;

    switch (iidx) {
        case I2C_CPU_INT_IIDX_STAT_SSTARTFG:
            gRxCount = 0;
            gTxCount = 0;
            gStopFlag = 0;
            
            //Preload first byte in case the controller immediately reads
            loadNextTargetTxByte();
            break;

        case I2C_CPU_INT_IIDX_STAT_SRXFIFOTRG:
            popSingleTargetRxByte();
            break;

        case I2C_CPU_INT_IIDX_STAT_STXFIFOTRG:
            loadNextTargetTxByte();
            break;

        case I2C_CPU_INT_IIDX_STAT_SSTOPFG:
            popSingleTargetRxByte();
            gRxLen = gRxCount;
            gStopFlag = 1;
            if (gRxLen > 0) {
                gRxReadyFlag = 1;
            }

            I2C0->SLAVE.SFIFOCTL |= I2C_SFIFOCTL_TXFLUSH_FLUSH;
            break;

        default:
            break;
    }
}

//Handle the interupt for the simulated RTC signal
void GROUP1_IRQHandler(void) {

    switch(GPIOA->CPU_INT.IIDX) {

        case GPIO_CPU_INT_IIDX_STAT_DIO26: {

            RTC_is_in = 1;

            break;
        }
        default: {
            break;
        }
    }


}

//Increment tim0count for delays in the main loop
void TIMG0_IRQHandler(void){


    switch(TIMG0->CPU_INT.IIDX){

        case GPTIMER_CPU_INT_IIDX_STAT_Z: {

                tim0count++;
                break;
            
        }
        default: break;
    }
}


#ifdef __cplusplus
}
#endif




void gpioConfig(void){

//Enable power and clock for GPIOA
GPIOA->GPRCM.RSTCTL = 0xB1000003;
GPIOA->GPRCM.PWREN = 0x26000001;

//Startup delay
delay_cycles(100);

//PA17 kill_sig as PA17
IOMUX->SECCFG.PINCM[17] = 0x000000081; 

//PA26 RTC_in as PA26 input
IOMUX->SECCFG.PINCM[26] =IOMUX_PINCM_INENA_ENABLE |
                         IOMUX_PINCM_PC_CONNECTED |
                         IOMUX_PINCM_PIPD_ENABLE |
                         0x00000001; 

//PA6 as reset indicator
IOMUX->SECCFG.PINCM[6] = 0x000000081; 

//Enable PA6 as output
GPIOA->DOE31_0 |= (1UL << 6);

//Enable PA17 as output
GPIOA->DOE31_0 |= (1UL << 17);

}

void uartConfig(void) {

//Reset UART1
UART1->GPRCM.RSTCTL = 0xB1000003;

//Activate UART1
UART1->GPRCM.PWREN = 0x26000001;

//Delay
delay_cycles(10000);

//PA13 for UART1 RX
IOMUX->SECCFG.PINCM[13] =  0x00040084;

//Disable UART1 
UART1->CTL0 &= ~0x01;

//Select bus clock (32 MHz)
UART1->CLKSEL = 0x08;

//No divide
UART1->CLKDIV = 0x00;

UART1->IBRD = 17U;
UART1->FBRD = 23U;

//8 bit, 1 stop, no parity
UART1->LCRH = 0x000000030;

UART1->CTL0 = UART_CTL0_RXE_ENABLE |
              UART_CTL0_ENABLE_ENABLE;

UART1->CPU_INT.ICLR = UART_CPU_INT_ICLR_RXINT_CLR;
UART1->CPU_INT.IMASK = UART_CPU_INT_IMASK_RXINT_SET;

NVIC_ClearPendingIRQ(UART1_INT_IRQn);
NVIC_EnableIRQ(UART1_INT_IRQn);
    
}

void inputCaptureConfig(void) {

//PA7 for input capture
IOMUX->SECCFG.PINCM[7] = 0x00040084;

//Reset timer
TIMG1->GPRCM.RSTCTL = GPTIMER_RSTCTL_KEY_UNLOCK_W |
                      GPTIMER_RSTCTL_RESETSTKYCLR_CLR |
                      GPTIMER_RSTCTL_RESETASSERT_ASSERT;

//Enable power to timer
TIMG1->GPRCM.PWREN = GPTIMER_PWREN_KEY_UNLOCK_W |
                     GPTIMER_PWREN_ENABLE_ENABLE;


delay_cycles(10000);

//Select bus clock
TIMG1->CLKSEL = 0x08;

//Prescale clock by 8 to get 4 MHz
TIMG1->CLKDIV = 0x07;

//Further divide clock down to 20 KHz
TIMG1->COMMONREGS.CPS = 199;

//Set reload register
TIMG1->COUNTERREGS.LOAD = 0xFFFF;

TIMG1->COMMONREGS.CCPD = GPTIMER_CCPD_C0CCP0_INPUT;

// Configure rising-edge capture
    TIMG1->COUNTERREGS.CCCTL_01[0] =
        GPTIMER_CCCTL_01_CCOND_CC_TRIG_RISE |
        GPTIMER_CCCTL_01_COC_CAPTURE;

    // Select CCP input
    TIMG1->COUNTERREGS.IFCTL_01[0] =
        GPTIMER_IFCTL_01_ISEL_CCPX_INPUT;

    // Enable CCU0 interrupt
    TIMG1->CPU_INT.ICLR = GPTIMER_CPU_INT_ICLR_CCD0_CLR |
                          GPTIMER_CPU_INT_ICLR_Z_CLR;
    TIMG1->CPU_INT.IMASK = GPTIMER_CPU_INT_IMASK_CCD0_SET |
                            GPTIMER_CPU_INT_IMASK_Z_SET;

    // Enable timer clock
    TIMG1->COMMONREGS.CCLKCTL = GPTIMER_CCLKCTL_CLKEN_ENABLED;

    // Configure NVIC
    NVIC_ClearPendingIRQ(TIMG1_INT_IRQn);
    NVIC_EnableIRQ(TIMG1_INT_IRQn);

    // Start timer
    TIMG1->COUNTERREGS.CTRCTL = GPTIMER_CTRCTL_EN_ENABLED |
                                GPTIMER_CTRCTL_REPEAT_REPEAT_1 |
                                GPTIMER_CTRCTL_CM_DOWN |
                                GPTIMER_CTRCTL_CVAE_LDVAL;

}

void i2cConfig(void) {

I2C0->GPRCM.RSTCTL = I2C_RSTCTL_KEY_UNLOCK_W | GPIO_RSTCTL_RESETSTKYCLR_CLR | GPIO_RSTCTL_RESETASSERT_ASSERT;
I2C0->GPRCM.PWREN = I2C_PWREN_KEY_UNLOCK_W | I2C_PWREN_ENABLE_ENABLE;

delay_cycles(10000);

//PA0 SDA
IOMUX->SECCFG.PINCM[0] = 0x02040083;

//PA1 SCL
IOMUX->SECCFG.PINCM[1] = 0x02040083;


I2C0->CLKSEL = I2C_CLKSEL_BUSCLK_SEL_ENABLE;
I2C0->CLKDIV = I2C_CLKDIV_RATIO_DIV_BY_1;

//Disable Analog Filter
I2C0->GFCTL &= ~(I2C_GFCTL_AGFEN_MASK);

I2C0->SLAVE.SOAR = (0x42 & I2C_SOAR_OAR_MASK) | I2C_SOAR_OAREN_ENABLE;

I2C0->SLAVE.SCTR = I2C_SCTR_TXEMPTY_ON_TREQ_ENABLE |
                    I2C_SCTR_TXWAIT_STALE_TXFIFO_ENABLE |
                    I2C_SCTR_ACTIVE_ENABLE;

I2C0->CPU_INT.ICLR = 0xFFFFFFFF;

//Configure Interrupts
I2C0->CPU_INT.IMASK =  I2C_CPU_INT_IMASK_SSTART_SET |
                       I2C_CPU_INT_IMASK_SSTOP_SET| 
                       I2C_CPU_INT_IMASK_SRXFIFOTRG_SET |
                       I2C_CPU_INT_IMASK_STXFIFOTRG_SET;

NVIC_ClearPendingIRQ(I2C0_INT_IRQn);
NVIC_EnableIRQ(I2C0_INT_IRQn);

}

void inputRTCconfig(void){

GPIOA->POLARITY31_16 &= ~GPIO_POLARITY31_16_DIO26_MASK;
GPIOA->POLARITY31_16 |= GPIO_POLARITY31_16_DIO26_RISE;

GPIOA->CPU_INT.ICLR = 1 << GPIO_CPU_INT_ICLR_DIO26_OFS;
GPIOA->CPU_INT.IMASK |= (1 << GPIO_CPU_INT_IMASK_DIO26_OFS);

NVIC_ClearPendingIRQ(GPIOA_INT_IRQn);
NVIC_EnableIRQ(GPIOA_INT_IRQn);

}

void tim0config(void){

    TIMG0->GPRCM.RSTCTL = GPTIMER_RSTCTL_KEY_UNLOCK_W |
                          GPTIMER_RSTCTL_RESETSTKYCLR_CLR |
                          GPTIMER_RSTCTL_RESETASSERT_ASSERT;
    
    TIMG0->GPRCM.PWREN = GPTIMER_PWREN_KEY_UNLOCK_W |
                         GPTIMER_PWREN_ENABLE_ENABLE;

    delay_cycles(10000);


    //Select BUSCLK
    TIMG0->CLKSEL = 0x08;

    //No clock divide
    TIMG0->CLKDIV = 0x00;

    //Prescaler to get 1 MHz clock
    TIMG0->COMMONREGS.CPS = 31;

    //Reload value to get clock period to 1 ms
    TIMG0->COUNTERREGS.LOAD = 999;

    TIMG0->CPU_INT.ICLR = GPTIMER_CPU_INT_ICLR_Z_CLR;

    TIMG0->CPU_INT.IMASK = GPTIMER_CPU_INT_IMASK_Z_SET;

    TIMG0->COMMONREGS.CCLKCTL = GPTIMER_CCLKCTL_CLKEN_ENABLED;

    //Enable interrupts
    NVIC_ClearPendingIRQ(TIMG0_INT_IRQn);

    NVIC_EnableIRQ(TIMG0_INT_IRQn);

    //Enable timer
    TIMG0->COUNTERREGS.CTRCTL =
        GPTIMER_CTRCTL_EN_ENABLED |
        GPTIMER_CTRCTL_REPEAT_REPEAT_1 |
        GPTIMER_CTRCTL_CM_DOWN |
        GPTIMER_CTRCTL_CVAE_LDVAL;


}

void wwdtConfig(void){

    WWDT0->GPRCM.RSTCTL = WWDT_RSTCTL_KEY_UNLOCK_W |
                          WWDT_RSTCTL_RESETSTKYCLR_CLR |
                          WWDT_RSTCTL_RESETASSERT_ASSERT;
    
    WWDT0->GPRCM.PWREN = WWDT_PWREN_KEY_UNLOCK_W |
                         WWDT_PWREN_ENABLE_ENABLE;

    delay_cycles(10000);

    //Primarily used for debugging
    WWDT0->PDBGCTL = WWDT_PDBGCTL_FREE_STOP;

    //Watchdog has WWDT_WWDTCTL0_PER_EN_15 set arbitrarly, this can be modified later in testing
    //Restart window is set to 0% for now, this can be changed later
    //This means the watchdog can be fed at any time during the period
    //For now, the watchdog period is 3 seconds
    WWDT0->WWDTCTL0 = WWDT_WWDTCTL0_KEY_UNLOCK_W |
                      WWDT_WWDTCTL0_MODE_WINDOW |
                      WWDT_WWDTCTL0_STISM_CONT |
                      WWDT_WWDTCTL0_WINDOW0_SIZE_0 |
                      WWDT_WWDTCTL0_WINDOW1_SIZE_0 |
                      WWDT_WWDTCTL0_PER_EN_15 |
                      (2 << WWDT_WWDTCTL0_CLKDIV_OFS);

    WWDT0->WWDTCTL1 = WWDT_WWDTCTL1_KEY_UNLOCK_W |
                      WWDT_WWDTCTL1_WINSEL_WIN0;
}
