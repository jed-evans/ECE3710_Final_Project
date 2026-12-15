#include "stm32l476xx.h"
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

//Size of UART2 buffer
#define BufferSize 100

//Size of UART3 buffer
#define BufferSize_UART3 4

//Size of I2C1 buffer
#define BufferSize_I2C1 8

//I2C address of watchdog MCU
#define WATCHDOG_ADDRESS (0x42 << 1)

//Watchdog health data
#define HEALTH_DATA     0xAA

//Delay function
void delay(unsigned int k);

//All initializations
void pinConfig();
void USART2_init();
void USART2_write(char *data);
void USART3_init();
void USART3_write(uint8_t *data);
void heartbeat_init();
void int_config();
void I2C_init();

//Buffers and variables for UART2
uint8_t USART2_Buffer_Rx[BufferSize];
char USART2_Buffer_Tx[BufferSize];
volatile uint32_t Rx2_Counter = 0;
volatile uint32_t Tx2_Counter = 0;
volatile uint32_t Tx_Len = 0;

//Reset buffer for UART3
volatile uint8_t USART3_Buffer_Tx[BufferSize_UART3] = {1, 1, 1, 1};
volatile uint32_t Tx3_Counter = 0;
volatile uint32_t Tx3_Len = 0;

//I2C functions and variables
uint8_t Data_Receive[BufferSize_I2C1];
uint8_t Data_Send[BufferSize_I2C1]; 
void I2C_Start(uint32_t DevAddress, uint8_t Size, uint8_t Direction);
void I2C_Stop(void);
void I2C_Stop(void);
void I2C_WaitLineIdle(void);
int8_t I2C_SendData(uint8_t SlaveAddress, uint8_t *pData, uint8_t Size);
int8_t I2C_ReceiveData(uint8_t SlaveAddress, uint8_t *pData, uint8_t Size);

//Timer related functions and variables
void run_heartbeat(void);
void disable_heartbeat(void);
volatile uint8_t pi_reset_set = 0;

//State machine for tests
typedef enum {
	
	TEST_IDLE,
	TEST_HEARTBEAT,
	TEST_RESET_COM,
	TEST_RTC,
	TEST_I2C,
	TEST_WATCHDOG
	
} TEST_STATE_VAR;

//State machine variable for tests
volatile TEST_STATE_VAR TEST_STATE = TEST_IDLE;

//List of commands to operate tests
typedef enum {
	
	COMMAND_IDLE,
	COMMAND_INITIALIZE,
	COMMAND_RTC_TEST,
	COMMAND_UART_TEST,
	COMMAND_NO_HEARTBEAT_TEST,
	COMMAND_TRIP_WATCHDOG,
	COMMAND_CHECK_WATCHDOG_HEALTH
	
} COMMAND_TEST_VAR;

//Variable for current running test
volatile COMMAND_TEST_VAR COMMAND_TEST = COMMAND_IDLE;

int main(void) {
	
//Configure GPIOs and UART2
pinConfig();
	
//Configure timer to output 1 Hz heartbeat signal
heartbeat_init();
run_heartbeat();

//Configure pin interrupts
int_config();

//Configure serial comms
USART2_init();
USART3_init();
I2C_init();

//Enable RX and disable TX interrupts
USART2->CR1 |= USART_CR1_RXNEIE;
USART2->CR1 &= ~USART_CR1_TXEIE;
	
//USART3 should never receive data, only transmit
USART3->CR1 &= ~USART_CR1_TXEIE;
	
NVIC_SetPriority(USART2_IRQn, 0);
NVIC_EnableIRQ(USART2_IRQn);
	
NVIC_SetPriority(USART3_IRQn, 1);
NVIC_EnableIRQ(USART3_IRQn);

NVIC_SetPriority(EXTI1_IRQn, 3);
NVIC_EnableIRQ(EXTI1_IRQn);

//Enable global hardware interrupts
__enable_irq();

//Seed random number generator
srand(time(NULL));

uint8_t is_initialized = 0;

//Messages to be displayed over USART2
char wait_message[] = "...\r\n";
char test_wdog_message[] = "Sending I2C command to timeout watchdog\r\n";
char sent_I2C_message2[] = "Watchdog Trip message sent over I2C\r\n";

char successful_test[] = "Test is successful, returning to idle test\r\n";


//Endless loop
while(1) {
	
	switch(TEST_STATE) {
		
		//No tests running
		case(TEST_IDLE): {
			
			//Move to the test depending on the command
			switch(COMMAND_TEST) {
				
				
				case(COMMAND_INITIALIZE): {
					
					if(!is_initialized) {
					
					//Welcome message
					USART2_write("Welcome to the MCU Flat Sat Testing Software\r\n");
					delay(1000);
					
					USART2_write("Initialized\r\n");
					delay(100);
						
					}
					is_initialized = 1;
					break;
					
				}
				
				//Test heartbeat
				case(COMMAND_NO_HEARTBEAT_TEST): {
					
					TEST_STATE = TEST_HEARTBEAT;
					break;
					
				}
				
				//Test UART Reset command
				case(COMMAND_UART_TEST): {
					
					TEST_STATE = TEST_RESET_COM;
					break;
					
				}
				
				//Test RTC interrupt
				case(COMMAND_RTC_TEST): {
					
					TEST_STATE = TEST_RTC;
					break;
					
				}
				
				//Test I2C for the watchdog health
				case(COMMAND_CHECK_WATCHDOG_HEALTH): {
					
					TEST_STATE = TEST_I2C;
					break;
					
				}
				
				//Trip watchdog
				case(COMMAND_TRIP_WATCHDOG): {
					
					TEST_STATE = TEST_WATCHDOG;
					break;
					
				}
				default: {
					
					COMMAND_TEST = COMMAND_INITIALIZE;
					break;
				}
			}
		
			break;
		}
		
		case(TEST_HEARTBEAT): {
			
			char heartbeat_test_message[] = "Deactivating heartbeat, waiting for reset signal\r\n";
			USART2_write(heartbeat_test_message);
			delay(1000);
			
			//Turn off timer supplying heartbeat
			disable_heartbeat();
			
			//Wait until interrupt occurs
			while(pi_reset_set == 0) {
				
				USART2_write(wait_message);
				delay(1000);
				
			}
			
			char pi_reset_set_message[] = "Reset Signal Set\r\n";
			USART2_write(pi_reset_set_message);
			delay(1000);
			
			
			char wait_to_release_reset[] = "Waiting for reset to be released\r\n";
			USART2_write(wait_to_release_reset);
			delay(1000);
			
			//Wait until interrupt occurs
			while(pi_reset_set == 1) {
				
				USART2_write(wait_message);
				delay(1000);
				
			}
			
			char pi_back_on[] = "Reset signal released\r\n";
			USART2_write(pi_back_on);
			delay(1000);
			
			//Turn heartbeat back on so the watchdog MCU does not keep firing the reset signal
			run_heartbeat();
 			
			char i2c_pending_message[] = "Random delay before I2C message\r\n";
			USART2_write(i2c_pending_message);
			delay(1000);
			
			//Random delay before sending I2C message
			uint32_t random_delay = 100U + ((uint32_t)rand() % 901U);
			delay(random_delay);
			
			//Arbitrary values, these can be changed later
			uint8_t heartbeat_reset_good[] = {1, 2, 3, 4}; 
			
			//Send the values to the watchdog MCU
			int8_t sendI2C = I2C_SendData(WATCHDOG_ADDRESS, heartbeat_reset_good, 4);
			
			
			char sent_I2C_message[] = "Reboot confirmation sent over I2C\r\n";
			USART2_write(sent_I2C_message);
			delay(1000);
			
			char read_back_watchdog_health[] = "Requesting the current watchdog MCU state\r\n";
			USART2_write(read_back_watchdog_health);
			delay(1000);
			
			uint8_t watchdog_health[8];
			
			int8_t receiveI2C = I2C_ReceiveData(WATCHDOG_ADDRESS, watchdog_health, 8);
			
			//Wait until the watchdog health data is received
			while(watchdog_health[0] != HEALTH_DATA) {
				
				USART2_write(wait_message);
				delay(1000);
				
			}
			
			//Test was successful
			USART2_write(successful_test);
			delay(1000);
			
			
			COMMAND_TEST = COMMAND_IDLE;
			
			TEST_STATE = TEST_IDLE;
			break;
		}

		
		case(TEST_RESET_COM): {
			char reset_test_message[] = "Sending UART reset command\r\n";
			USART2_write(reset_test_message);
			delay(1000);
	
			//Arbitrary encoding for reset command, should be changed in future development
			uint8_t reset_com[] = {1, 0, 1,1};
			USART3_write(reset_com);
			delay(1000);
			
			char reset_sent[] = "UART reset command sent\r\n";
			USART2_write(reset_test_message);
			delay(1000);
			
			char wait_delay[] = "Wait for watchdog MCU to reboot\r\n";
			USART2_write(wait_delay);
			delay(1000);
			
			//Delay to wait for watchdog MCU to reboot
			for(volatile int i = 0; i < 40; i++) {
				
				USART2_write(wait_message);
				delay(1000);
				
			}
			
			char confirm_rebooting[] = "Check over I2C if watchdog MCU is running\r\n";
			USART2_write(confirm_rebooting);
			delay(1000);
			
			uint8_t watchdog_health[8];
			
			int8_t receiveI2C = I2C_ReceiveData(WATCHDOG_ADDRESS, watchdog_health, 8);
			
			//Wait until health data is received
			while(watchdog_health[0] != HEALTH_DATA) {
				
				USART2_write(wait_message);
				delay(1000);
			}
			USART2_write(successful_test);
			delay(1000);
			
			
			COMMAND_TEST = COMMAND_IDLE;
			
			TEST_STATE = TEST_IDLE;
			
			break;
			
		}
		
		case(TEST_RTC): {
			
			char rtc_test_message[] = "Set RTC pin high\r\n";
			
			//Set RTC pin high
			GPIOB->ODR |= GPIO_ODR_OD3;
			USART2_write(rtc_test_message);
			delay(1000);
			
			//Set RTC pin low
			GPIOB->ODR &= ~GPIO_ODR_OD3;
	
			char rand_delay_message[] = "Random Delay before confirming over I2C\r\n";
			USART2_write(rand_delay_message);
			delay(1000);
			
			//Random delay before I2C confirmation
			uint32_t random_delay_2 = 100U + ((uint32_t)rand() % 901U);
			delay(random_delay_2);
			
			char i2c_confirm[] = "Send I2C confirmation\r\n";
			USART2_write(i2c_confirm);
			delay(1000);
			
			//Arbitrary data, should be changed later in development
			uint8_t i2c_reset_good[] = {5, 6, 7, 8};
			
			int8_t confirmed_I2C = I2C_SendData(WATCHDOG_ADDRESS, i2c_reset_good, 4);
			
			char sent_I2C_message[] = "Reboot confirmation sent over I2C, waiting for reset\r\n";
			USART2_write(sent_I2C_message);
			delay(1000);
			
			//Wait for reset signal 
			while(pi_reset_set == 0) {
				
				USART2_write(wait_message);
				delay(1000);
				
			}
			
			char pi_reset_set_message[] = "Reset Signal Set\r\n";
			USART2_write(pi_reset_set_message);
			delay(1000);
			
			
			char wait_to_release_reset[] = "Waiting for reset to be released\r\n";
			USART2_write(wait_to_release_reset);
			delay(1000);
			
			//Wait for reset signal to be released
			while(pi_reset_set == 1) {
				
				USART2_write(wait_message);
				delay(1000);
				
			}
			
			char pi_back_on[] = "Pi is back on\r\n";
			USART2_write(pi_back_on);
			delay(1000);
			
			char i2c_pending_message[] = "Random delay before I2C message\r\n";
			USART2_write(i2c_pending_message);
			delay(1000);
			
			//Random delay before checking I2C
			uint32_t random_delay = 100U + ((uint32_t)rand() % 901U);
			delay(random_delay);
			
			//Arbitrary data, should be changed later in development
			uint8_t reset_good[] = {1, 2, 3, 4}; 
			
			int8_t sendI2C = I2C_SendData(WATCHDOG_ADDRESS, reset_good, 4);
			
			char sent_I2C_message2[] = "Reboot confirmation sent over I2C\r\n";
			USART2_write(sent_I2C_message2);
			delay(1000);
			
			char resetting_mcu[] = "Waiting for watchdog to reset\r\n";
			USART2_write(resetting_mcu);
			delay(1000);
			
			USART2_write(wait_message);
			delay(1000);
			
			//Wait for watchdog MCU to reboot
			for(volatile int i = 0; i < 50; i++) {
				
				USART2_write(wait_message);
				delay(1000);
				
			}
			
			char confirm_rebooting[] = "Check over I2C if watchdog MCU is running\r\n";
			USART2_write(confirm_rebooting);
			delay(1000);
			
			uint8_t watchdog_health[8];
			
			int8_t receiveI2C = I2C_ReceiveData(WATCHDOG_ADDRESS, watchdog_health, 8);
			
			//Wait until health data is received
			while(watchdog_health[0] != HEALTH_DATA) {
				
				USART2_write(wait_message);
				delay(1000);
			}
			
			char read_back_watchdog_health[] = "Requesting the current watchdog MCU state\r\n";
			USART2_write(read_back_watchdog_health);
			delay(1000);
			
			uint8_t watchdog_health_recheck[8];
			
			int8_t receiveI2C_again = I2C_ReceiveData(WATCHDOG_ADDRESS, watchdog_health_recheck, 8);
			
			//Check again
			while(watchdog_health_recheck[0] != HEALTH_DATA) {
				
				USART2_write(wait_message);
				delay(1000);
				
			}
			
			USART2_write(successful_test);
			delay(1000);
			
			
			COMMAND_TEST = COMMAND_IDLE;
			
			TEST_STATE = TEST_IDLE;
			
			break;
			
		}
		
		case(TEST_I2C): {
			
			char i2c_test[] = "Verify I2C health check\r\n";
			USART2_write(i2c_test);
			delay(1000);
			
			char health_request[] = "Requesting health data from watchdog MCU\r\n";
			USART2_write(health_request);
			delay(1000);
			
			uint8_t watchdog_health[8];
			
			int8_t receiveI2C = I2C_ReceiveData(WATCHDOG_ADDRESS, watchdog_health, 8);
			
			//Wait until health data is received
			while(watchdog_health[0] != HEALTH_DATA) {
				
				USART2_write(wait_message);
				delay(1000);
			}
			
			char good_data_message[] = "Health data was received successfully\r\n";
			USART2_write(good_data_message);
			delay(1000);
			
			USART2_write(successful_test);
			delay(1000);
			
			
			COMMAND_TEST = COMMAND_IDLE;
			
			TEST_STATE = TEST_IDLE;
			
			break;
			
			
		}
		
		case(TEST_WATCHDOG): {
		
			USART2_write(test_wdog_message);
			delay(1000);
			
			//Specific command to trip watchdog, should be changed later
			uint8_t wdog_trip[] = {7, 7, 7, 7}; 
			
			int8_t sendI2C = I2C_SendData(WATCHDOG_ADDRESS, wdog_trip, 4);
			delay(1000);
		
			USART2_write(sent_I2C_message2);
			delay(1000);
			
			char wait_delay[] = "Wait for watchdog MCU to reboot\r\n";
			USART2_write(wait_delay);
			delay(1000);
			
			//Wait for watchdog MCU to reboot
			for(volatile int i = 0; i < 20; i++) {
				
				USART2_write(wait_message);
				delay(1000);
				
			}
			
			char confirm_rebooting[] = "Check over I2C if watchdog MCU is running\r\n";
			USART2_write(confirm_rebooting);
			delay(1000);
			
			uint8_t watchdog_health[8];
			
			int8_t receiveI2C = I2C_ReceiveData(WATCHDOG_ADDRESS, watchdog_health, 8);
			
			//Wait until health data is received
			while(watchdog_health[0] != HEALTH_DATA) {
				
				USART2_write(wait_message);
				delay(1000);
			}

			USART2_write(successful_test);
			delay(1000);
			
			
			COMMAND_TEST = COMMAND_IDLE;
			
			TEST_STATE = TEST_IDLE;
			
			break;
			
		} 
		
		default: {
			
			TEST_STATE = TEST_IDLE;
			break;
		}
		
	}
	
	
}

//Safety loop	
while(1) {}
	
}


//UART interrupt handler
void USART2_IRQHandler(void) {
	
	//If data received
	if(USART2->ISR & USART_ISR_RXNE) {
	
		//Load data into RX buffer
		USART2_Buffer_Rx[Rx2_Counter] = USART2->RDR;

		//Based on user input, this selects a test to run
		switch(USART2_Buffer_Rx[Rx2_Counter]){
			
			case '1': {
				
					COMMAND_TEST = COMMAND_INITIALIZE;
					break;
				
			}
			case '2': {
				
					COMMAND_TEST = COMMAND_RTC_TEST;
					break;
				
			}
			case '3': {
				
				
					COMMAND_TEST = COMMAND_UART_TEST;
					break;
			}
			case '4': {
				
					COMMAND_TEST = COMMAND_NO_HEARTBEAT_TEST;
					break;
				
			}
			case '5': {
				
					COMMAND_TEST = COMMAND_TRIP_WATCHDOG;
					break;
				
			}
			case '6': {
				
					COMMAND_TEST = COMMAND_CHECK_WATCHDOG_HEALTH;
					break;
			}
			
			default: break;
			
		}
			
		//Increment Rx counter
		(Rx2_Counter)++;

		//If buffer is full
		if((Rx2_Counter) >= BufferSize) {
			
			//Reset the RX buffer index to write over the data
			(Rx2_Counter) = 0;
		}		
	}
	
	//If data to be transmitted
	if((USART2->ISR & USART_ISR_TXE) && (USART2->CR1 & USART_CR1_TXEIE)) {
		
		if(Tx2_Counter < Tx_Len){

			//Put data into the TDR register
			USART2->TDR = USART2_Buffer_Tx[Tx2_Counter] & 0xFF;
		
			//Increment TX index
			(Tx2_Counter)++;
		}
		else {
			
			//Reset TX index if buffer is full
			(Tx2_Counter) = 0;
			
			//Disable TX interrupt after buffer is sent
			USART2->CR1 &= ~USART_CR1_TXEIE;
		}
	}
}

void USART3_IRQHandler(void) {
	
	//Only the TX of the UART is used
	if((USART3->ISR & USART_ISR_TXE) && (USART3->CR1 & USART_CR1_TXEIE)) {
		
		if(Tx3_Counter < Tx3_Len){

			//Put data into the TDR register
			USART3->TDR = USART3_Buffer_Tx[Tx3_Counter] & 0xFF;
		
			//Increment TX index
			(Tx3_Counter)++;
		}
		else {
			
			//Reset TX index if buffer is full
			(Tx3_Counter) = 0;
			
			//Disable TX interrupt after buffer is sent
			USART3->CR1 &= ~USART_CR1_TXEIE;
		}
	}
	
	
}


void EXTI1_IRQHandler(void) {
	if((EXTI->PR1 & EXTI_PR1_PIF1) == EXTI_PR1_PIF1) {
		
		//pi_reset_set = 1;
		if ((GPIOB->IDR & GPIO_IDR_ID1) != 0U) {
			pi_reset_set = 1;
		} else {
			pi_reset_set = 0;
		}
		
	
		EXTI->PR1 |= EXTI_PR1_PIF1;
	}
	
}


//Configure pins
void pinConfig() {
	
	//Enable clock for GPIOB
	RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
	
	//Clear GPIOB PB0-3
	GPIOB->MODER &= 0xFFFFFF00;
	
	//GPIOB PB3 as output
	GPIOB->MODER |= GPIO_MODER_MODE3_0;

	//Enable clock for GPIOA
	RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
	
	//Set GPIOA PA2 and PA3 as alternate function modes
	GPIOA->MODER &= 0xFFFFFF0F;
	GPIOA->MODER |= 0x000000A0;
	
	//Set AFR for GPIOA PA2 and PA3
	GPIOA->AFR[0] |= 0x77 << (4*2);
	
	//Set GPIOA PA2 and PA3 to fast speed
	GPIOA->OSPEEDR &= 0xFFFFFF0F;
	GPIOA->OSPEEDR |= 0x000000A0;
	
	//Enable Pull-Up resistors for GPIOA PA2 and PA3
	GPIOA->PUPDR &= 0xFFFFFF0F;
	GPIOA->PUPDR |= 0x00000050;
	
	//Set GPIOA PA2 and PA3 to Push-Pull
	GPIOA->OTYPER &= 0xFFFFFFF3;
	
	//Enable USART2 clock
	RCC->APB1ENR1 |= RCC_APB1ENR1_USART2EN;

	//Select SYSCLK as USART2 clock source
	RCC->CCIPR &= ~(RCC_CCIPR_USART2SEL);
	RCC->CCIPR |= RCC_CCIPR_USART2SEL_0;
	
	
	//Enable clock for GPIOC
	RCC->AHB2ENR |= RCC_AHB2ENR_GPIOCEN;
	
	//PC4 as USART3 Tx, PC5 as USART3 Rx
	GPIOC->MODER &= ~(GPIO_MODER_MODE4 | GPIO_MODER_MODE5);
	
	//Alternate function modes for PC4 and PC5
	GPIOC->MODER |= GPIO_MODER_MODE4_1 | GPIO_MODER_MODE5_1;
	
	GPIOC->AFR[0] &= ~((0xFU << (4U * 4U)) | (0xFU << (4U * 5U)));
	GPIOC->AFR[0] |= ((7U << (4U * 4U)) | (7U << (4U * 5U)));
	
	GPIOC->OSPEEDR &= ~(GPIO_OSPEEDER_OSPEEDR4 | GPIO_OSPEEDER_OSPEEDR5);
	GPIOC->OSPEEDR |= GPIO_OSPEEDER_OSPEEDR4_1 | GPIO_OSPEEDER_OSPEEDR5_1;
	
	//Enable pullups
	GPIOC->PUPDR &= ~(GPIO_PUPDR_PUPD4 | GPIO_PUPDR_PUPD5);
	GPIOC->PUPDR |= GPIO_PUPDR_PUPD4_0 | GPIO_PUPDR_PUPD5_0;	
	
	GPIOC->OTYPER &= ~(GPIO_OTYPER_OT4 | GPIO_OTYPER_OT5);
	
	RCC->APB1ENR1 |= RCC_APB1ENR1_USART3EN;
	RCC->CCIPR &= ~RCC_CCIPR_USART3SEL;
	RCC->CCIPR |= RCC_CCIPR_USART3SEL_0;
	
	
		
}

//Configure USART2
void USART2_init() {
	
	//Disable USART2
	USART2->CR1 &= ~USART_CR1_UE;
	
	//Set data length to 8 bits
	USART2->CR1 &= ~USART_CR1_M;
	
	//1 stop bit
	USART2->CR2 &= ~USART_CR2_STOP;
	
	//No parity
	USART2->CR1 &= ~USART_CR1_PCE;
	
	//Oversample by 16
	USART2->CR1 &= ~USART_CR1_OVER8;
	
	//Calculated using 4 MHz MSI clock
	USART2->BRR = 0x1A0;
	
	//Enable TX and RX
	USART2->CR1 |= (USART_CR1_TE | USART_CR1_RE);
	
	//Enable USART2
	USART2->CR1 |= USART_CR1_UE;
	
	//Verify that USART2 is ready for transmission
	while((USART2->ISR & USART_ISR_TEACK) == 0);
	
	//Verify that USART2 is ready for reception
	while((USART2->ISR & USART_ISR_REACK) == 0);
	
}

void USART2_write(char *data){
	
		//Disable RX interrupt while processing request
		USART2->CR1 &= ~USART_CR1_RXNEIE;
		
		
		//Put result in TX buffer to be transmitted
		Tx_Len = snprintf(USART2_Buffer_Tx, BufferSize, "%s", data);
		
		//Reset TX index
		Tx2_Counter = 0;
		
		//Enable TX interrupt to transmit
		USART2->CR1 |= USART_CR1_TXEIE;
		
		//Re-enable RX interrupt
		USART2->CR1 |= USART_CR1_RXNEIE;
	
}


void USART3_init() {
	
		USART3->CR1 &= ~USART_CR1_UE;
		USART3->CR1 &= ~USART_CR1_M;
		USART3->CR2 &= ~USART_CR2_STOP;
		USART3->CR1 &= ~USART_CR1_PCE;
		USART3->CR1 &= ~USART_CR1_OVER8;
	
		//For 115200 baud with 4MHz clock
		USART3->BRR = 0x23;
	
		USART3->CR1 |= (USART_CR1_TE | USART_CR1_RE);
		USART3->CR1 |= USART_CR1_UE;
		while((USART3->ISR & USART_ISR_TEACK) == 0);
		while((USART3->ISR & USART_ISR_REACK) == 0);
}

void USART3_write(uint8_t *data){
	
		for(int i = 0; i < BufferSize_UART3; i++) {
			
			USART3_Buffer_Tx[i] = data[i];
		
		}
	
	
		//Disable RX interrupt while processing request
		USART3->CR1 &= ~USART_CR1_RXNEIE;
		
		
		//Put result in TX buffer to be transmitted
		Tx3_Len = BufferSize_UART3;
		
		//Reset TX index
		Tx3_Counter = 0;
		
		//Enable TX interrupt to transmit
		USART3->CR1 |= USART_CR1_TXEIE;
		
		//Re-enable RX interrupt
		USART3->CR1 |= USART_CR1_RXNEIE;
	
}

void heartbeat_init() {
	
	//PB0 as alternate function mode (TIM3_CH3)
	GPIOB->MODER &= 0xFFFFFFFC;
	GPIOB->MODER |= 0x00000002;
	
	GPIOB->AFR[0] &= ~(0xF << 0);
	GPIOB->AFR[0] |= (2U << 0);
	
	RCC->APB1ENR1 |= RCC_APB1ENR1_TIM3EN;
	
	TIM3->CR1 &= ~TIM_CR1_DIR;
	
	//Divide timer clock by 2000
	TIM3->PSC = 1999;
	
	//Timer has full period of 1 second
	TIM3->ARR = 999;
	
	TIM3->CCMR2 &= ~TIM_CCMR2_OC3M;
	
	TIM3->CCMR2 |= TIM_CCMR2_OC3M_0 | TIM_CCMR2_OC3M_1;
	
	TIM3->CCER &= ~TIM_CCER_CC1P;
	
	TIM3->CCER |= TIM_CCER_CC3E;
	
}

void run_heartbeat(void) {
	
	TIM3->CR1 |= TIM_CR1_CEN;
}

void disable_heartbeat(void) {
	
	TIM3->CR1 &= ~(TIM_CR1_CEN);
}


void int_config(void) {
	
	GPIOB->PUPDR &= ~GPIO_PUPDR_PUPD1;
	GPIOB->PUPDR |= GPIO_PUPDR_PUPD1_1;
	
	RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
	
	//Set interrupts for PB1
	SYSCFG->EXTICR[0] &= ~SYSCFG_EXTICR1_EXTI1;
	SYSCFG->EXTICR[0] |= SYSCFG_EXTICR1_EXTI1_PB;

	//Enable rising edge trigger for EXTI1-2
	EXTI->RTSR1 |= EXTI_RTSR1_RT1;

	//Disable falling edge trigger for EXTI1-2
	EXTI->FTSR1 |= EXTI_FTSR1_FT1;

	//Enable EXTI1-2 interrupts
	EXTI->IMR1 |= EXTI_IMR1_IM1;
}

void I2C_init(void) {
		
	//I2C1 clock enable
	RCC->APB1ENR1 |= RCC_APB1ENR1_I2C1EN;
	
	//Clear bits
	RCC->CCIPR &= ~RCC_CCIPR_I2C1SEL;
	
	//Select SYSCLK
	RCC->CCIPR |= RCC_CCIPR_I2C1SEL_0;
	
	//Reset I2C1
	RCC->APB1RSTR1 |= RCC_APB1RSTR1_I2C1RST;
	RCC->APB1RSTR1 &= ~RCC_APB1RSTR1_I2C1RST;
	
	//PB6 for I2C1 SCL, PB7 for I2C1 SDA
	GPIOB->MODER &= ~(GPIO_MODER_MODE6 | GPIO_MODER_MODE7);
	GPIOB->MODER |= GPIO_MODER_MODE6_1 | GPIO_MODER_MODE7_1;
	
	GPIOB->OTYPER |= (GPIO_OTYPER_OT6 | GPIO_OTYPER_OT7);
	
	// AF4 for I2C1
  GPIOB->AFR[0] &= ~((0xF << 24) | (0xF << 28));
  GPIOB->AFR[0] |=  ((4U << 24) | (4U << 28));

	
	//Disable I2C1
	I2C1->CR1 &= ~I2C_CR1_PE;
	
	I2C1->CR1 &= ~I2C_CR1_ANFOFF;
	I2C1->CR1 &= ~I2C_CR1_DNF;
	I2C1->CR1 &= ~I2C_CR1_NOSTRETCH;
	
	//Clear prescaler
	I2C1->TIMINGR &= ~I2C_TIMINGR_PRESC;
	
	//SCLDEL - data setup time
	I2C1->TIMINGR |= 4U << 20;
	
	//SDAEL - data hold time
	I2C1->TIMINGR |= 2U << 16;
	
	//SCLH - high clock period
	I2C1->TIMINGR |= 15U << 8;
	
	//SCLL - low clock period
	I2C1->TIMINGR |= 19U << 0;
	
	I2C1->OAR1 &= ~I2C_OAR1_OA1EN;
	I2C1->OAR2 &= ~(I2C_OAR2_OA2EN);
	
	
  I2C1->CR2  &= ~(I2C_CR2_ADD10 | I2C_CR2_AUTOEND);
	
	I2C1->CR1 |= I2C_CR1_PE;
	
	
}

void I2C_Start(uint32_t DevAddress, uint8_t Size, uint8_t Direction) {

	uint32_t tmpreg = I2C1->CR2;
	tmpreg &= ~((uint32_t)(I2C_CR2_SADD | I2C_CR2_NBYTES |
												 I2C_CR2_RELOAD | I2C_CR2_AUTOEND |
												 I2C_CR2_RD_WRN | I2C_CR2_START |
												 I2C_CR2_STOP));
	
	
	if (Direction == 1) {
		
		//Read from Slave device
		tmpreg |= I2C_CR2_RD_WRN;
	}
	else{
		
		//Write to slave device
		tmpreg &= ~I2C_CR2_RD_WRN;  
	}



	tmpreg |= (uint32_t)(((uint32_t) DevAddress & I2C_CR2_SADD) |
											(((uint32_t) Size << 16) & I2C_CR2_NBYTES));
	
	tmpreg |= I2C_CR2_START;
	I2C1->CR2 = tmpreg; 
}

void I2C_Stop(void){

	//Generate stop bit after the current byte has been transferred
	I2C1->CR2 |= I2C_CR2_STOP;

	//Wait until STOPF flag is reset
	while( (I2C1->ISR & I2C_ISR_STOPF) == 0 );
	
	I2C1->ICR |= I2C_ICR_STOPCF; 
}


void I2C_WaitLineIdle(void){

//Wait until I2C bus is ready
while( (I2C1->ISR & I2C_ISR_BUSY) == I2C_ISR_BUSY );
} 



int8_t I2C_SendData(uint8_t SlaveAddress, uint8_t *pData, uint8_t Size) {

	int i;
	if (Size <= 0 || pData == NULL) return -1;

	//Wait until line is idle
	I2C_WaitLineIdle();
	
	I2C1->ICR = (I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF);

	I2C_Start(SlaveAddress, Size, 0);
	
	for (i = 0; i < Size; i++) {

		//Wait until TC flag is set
		while( (I2C1->ISR & (I2C_ISR_TXIS | I2C_ISR_NACKF)) == 0 );
	
			if ((I2C1->ISR & I2C_ISR_NACKF) != 0U) {
						
						I2C1->ICR |= I2C_ICR_NACKCF;
            I2C_Stop();
            return -1;
        }

	I2C1->TXDR = (uint32_t)pData[i] & I2C_TXDR_TXDATA;
	
}

	while((I2C1->ISR & (I2C_ISR_TC | I2C_ISR_NACKF)) == 0);
		if( (I2C1->ISR & I2C_ISR_NACKF) != 0 ) {
	
		I2C1->ICR |= I2C_ICR_NACKCF;
	
		I2C_Stop();
		return -1;

	}
	
	I2C_Stop();
	return 0; 
}



int8_t I2C_ReceiveData(uint8_t SlaveAddress, uint8_t *pData, uint8_t Size) {

	int i;
	if (Size <= 0 || pData == NULL) return -1;
	I2C_WaitLineIdle();

	I2C1->ICR = (I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF);
	
	//Receive from slave device
	I2C_Start(SlaveAddress, Size, 1);

	for (i = 0; i < Size; i++) {

		while( (I2C1->ISR & I2C_ISR_RXNE) == 0 );
		pData[i] = I2C1->RXDR & I2C_RXDR_RXDATA;
	}
	
	//Wait until TCR flag is set
	while((I2C1->ISR & I2C_ISR_TC) == 0);
	
	I2C_Stop();
	return 0; 

}

void delay(unsigned int k) {
	
	//Delay loop
	for(unsigned int i = 0; i < k; i++) {
		for(int j = 0; j < 80; j ++);
	}
	
	
}
