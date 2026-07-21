
#include <stdint.h>
#include <stdio.h>

// These values are calculated based on the system clock clock being 144MHz
// The print function bellow will print the actual baud rate
// if the clock or divider is different.
//                     TS1           TS2            BRP
#define BAUD_25kbps ( ( 5 << 16 ) | ( 4 << 20 ) | ( 479 / AHB1_DIV ) )
#define BAUD_50kbps ( ( 5 << 16 ) | ( 4 << 20 ) | ( 239 / AHB1_DIV ) )
#define BAUD_100kbps ( ( 5 << 16 ) | ( 4 << 20 ) | ( 119 / AHB1_DIV ) )
#define BAUD_125kbps_MAX_TOLERANCE ( ( 3 << 24 ) | ( 10 << 16 ) | ( 3 << 20 ) | ( 35 ) )
#define BAUD_250kbps ( ( 5 << 16 ) | ( 4 << 20 ) | ( 47 / AHB1_DIV ) )
// 500kbps: SJW = 3tq, TS1 = 14tq, TS2 = 3tq, BRP = 8 (Total = 18tq, Sample = 83.3%)
#define BAUD_500kbps ( ( 2 << 24 ) | ( 13 << 16 ) | ( 2 << 20 ) | ( 7 ) )
// 750kbps: SJW = 3tq, TS1 = 8tq, TS2 = 3tq, BRP = 8 (Total = 12tq, Sample = 75%)
#define BAUD_750kbps ( ( 2 << 24 ) | ( 7 << 16 ) | ( 2 << 20 ) | ( 7 ) )
#define BAUD_1Mbps ( ( 13 << 16 ) | ( 2 << 20 ) | ( 3 ) )

#define STATUS_OK ( CAN_TSTATR_RQCP0 | CAN_TSTATR_TXOK0 )

// USER CONFIGURATION
#define USE_EXTENDED_ID 0
#define TRANSMIT 0 // Set to 1 to transmit messages, 0 to receive messages
#define FIFO 0 // Use FIFO 0/1
#define BAUD BAUD_1Mbps


#if USE_EXTENDED_ID
// 29 bit id
#define ID 0xBADC0DE
#else// 11 bit id
#define ID 0x68
#endif


static inline uint32_t GetAPB1Div( void );
#if TRANSMIT
static int Transmit( const uint8_t *src, size_t size );
static int MessageSent( int mailbox );
#else
static size_t Receive( uint8_t *dst, uint32_t *id, uint8_t fifo );
#endif

int main()
{
	SystemInit();

    #if TRANSMIT
    printf( "\r\n\r\n=== BOOTING AS TRANSMITTER ===\r\n" );
    #else
    printf( "\r\n\r\n=== BOOTING AS RECEIVER ===\r\n" );
    #endif
	// 1. Enable Clocks (Must happen BEFORE writing to AFIO)
    RCC->APB2PCENR |= RCC_APB2Periph_AFIO | RCC_APB2Periph_GPIOB;
    RCC->APB1PCENR |= RCC_APB1Periph_CAN1;

    funGpioInitAll(); 

    // 2. Force the Alternate Function Remap using raw bits
    // Bits [14:13] in PCFR1 control the CAN remap. 
    // '00' = PA11/12 | '10' = PB8/9 | '11' = PD0/1
    AFIO->PCFR1 &= ~(3 << 13); // Brutally clear bits 13 and 14
    AFIO->PCFR1 |=  (2 << 13); // Force '10' (Remap 1 to PB8 and PB9)

    // 3. Configure the GPIO
    funPinMode( PB8, GPIO_CFGLR_IN_FLOAT );        // RX (Listening to the 3.3V)
    funPinMode( PB9, GPIO_CFGLR_OUT_50Mhz_AF_PP ); // TX (Driving the bus)
	funPinMode( PB12, GPIO_CFGLR_OUT_10Mhz_PP );   // LED1
    funPinMode( PB13, GPIO_CFGLR_OUT_10Mhz_PP );   // LED2

	funPinMode( PA4,     GPIO_CFGLR_OUT_10Mhz_PP ); // Set STB to output
	funDigitalWrite( PA4,     FUN_LOW ); // Set STB LOW
	// Wake up
	CAN1->CTLR &= ( ~(uint32_t)CAN_CTLR_SLEEP );
	// Initialise
	CAN1->CTLR |= CAN_CTLR_INRQ;
	CAN1->CTLR &= ~(uint32_t)CAN_CTLR_NART;

	printf( "Entering CAN Init mode..." );
	// Wait for intialisation to complete
	while ( !( CAN1->STATR & CAN_STATR_INAK ) )
		;
	printf( "Done\n" );

	printf( "System Core Clock: %uMHz\n", FUNCONF_SYSTEM_CORE_CLOCK / 1000000 );
	CAN1->BTIMR = BAUD;

	// Loopback mode for testing
	//CAN1->BTIMR |= CAN_BTIMR_LBKM;

	const uint32_t ts1 = ( CAN1->BTIMR & CAN_BTIMR_TS1 ) >> 16;
	const uint32_t ts2 = ( CAN1->BTIMR & CAN_BTIMR_TS2 ) >> 20;
	const uint32_t brp = CAN1->BTIMR & CAN_BTIMR_BRP;
	const uint32_t baud = ( FUNCONF_SYSTEM_CORE_CLOCK / GetAPB1Div() ) / ( ( ts1 + ts2 + 3 ) * ( brp + 1 ) );
	printf( "CAN Baud Rate: %lubps\n", baud );

    printf("Actual APB1 Clock: %lu Hz\n", FUNCONF_SYSTEM_CORE_CLOCK / GetAPB1Div());
#if USE_EXTENDED_ID
	// Set the CAN filter for extended ID
	CAN1->sTxMailBox[FIFO].TXMIR = ( ( ID << 3 ) & CAN_TXMI0R_EXID ) | CAN_TXMI0R_IDE;
#else
	// Set the CAN filter for standard ID
	CAN1->sTxMailBox[FIFO].TXMIR = ( ID << 21 ) & CAN_TXMI0R_STID;
#endif

	// Set up rx filter
	CAN1->FCTLR |= FCTLR_FINIT; // Enter initialisation mode
	{
		static const size_t filter_id = 0; // Filter 0

		// Set ID to match
		CAN1->sFilterRegister[filter_id].FR1 = 0x0;
		// Set which bits of the ID to match (mask)
		CAN1->sFilterRegister[filter_id].FR2 = 0; // Accept all messages

		CAN1->FAFIFOR = ( FIFO << filter_id ); // assign filter to FIFO
		CAN1->FMCFGR = ( 0 << filter_id ); // 1: id mode, 0: mask mode
		CAN1->FSCFGR = ( 1 << filter_id ); // 1: 32 bit filter, 0: 16 bit filter
		CAN1->FWR = ( 1 << filter_id ); // enable filter
	}
	CAN1->FCTLR &= ~FCTLR_FINIT; // Exit initialisation mode

	CAN1->CTLR &= ~(uint32_t)CAN_CTLR_INRQ;
	printf( "Exiting CAN Init mode..." );
	// Wait for intialisation to complete
	while ( CAN1->STATR & CAN_STATR_INAK )
		;
	printf( "Done\n" );

	uint8_t data[8] = {0x00, 0x00, 0xBA, 0xDC, 0x0D, 0xE5, 0x00, 0x00 };

#if TRANSMIT
	while ( 1 )
	{
		printf( "Sending message with ID 0x%08X: ", ID );
		for ( size_t i = 0; i < 8; i++ )
		{
			printf( "%02X ", data[i] );
		}
		printf( "\n" );
		funDigitalWrite( PB13, FUN_LOW);
		const int mailbox = Transmit( data, 8 );
		if ( mailbox != -1 )
		{
			uint32_t timeout = 0xFFFFF;
			while ( !MessageSent( mailbox ) && --timeout )
				; // Wait for message to be sent
			if ( timeout == 0 )
				printf( "Message sending timed out on mailbox %d\n", mailbox );
			else
				printf( "Message sent successfully on mailbox %d\n", mailbox );
						funDigitalWrite( PB13, FUN_HIGH);

		}
		else
		{
			printf( "Failed to send message, no available mailboxes.\n" );
		}

		Delay_Ms( 1000 );
	}
#else
	while ( 1 )
	{
		const uint32_t messages = CAN1->RFIFO0 & CAN_RFIFO0_FMP0;

		// --- THE DEEP HARDWARE SCAN ---
        uint32_t errsr = CAN1->ERRSR;
        uint8_t rec = (errsr >> 24) & 0xFF;
        uint8_t lec = (errsr >> 4) & 0x07;
        
        printf("REC: %u | LEC: %u | ", rec, lec);
        
        switch(lec) {
            case 0: printf("No Error\n"); break;
            case 1: printf("Stuff Error (Timing mismatch)\n"); break;
            case 2: printf("Form Error (Logic shifter is too slow)\n"); break;
            case 3: printf("ACK Error (Nobody listening)\n"); break;
            case 4: printf("Bit Recessive Error\n"); break;
            case 5: printf("Bit Dominant Error\n"); break;
            case 6: printf("CRC Error (Clock drift)\n"); break;
            default: printf("Unknown\n");
        }
        // ------------------------------
        funDigitalWrite( PB12, FUN_LOW );
		funDigitalWrite( PB13, FUN_HIGH);


		if ( messages )
		{
			uint32_t id = 0;
			const size_t numbytes = Receive( data, &id, FIFO );
			printf( "FIFO: %d/3: %d bytes from 0x%08X: ", (int)messages, (int)numbytes, (int)id );
			for ( size_t i = 0; i < numbytes; i++ )
			{
				printf( "%02X ", data[i]);
			}
			printf( "\n" );
            funDigitalWrite( PB12, FUN_HIGH); 
		}
		Delay_Ms( 50 );
	}
#endif
}

static inline uint32_t GetAPB1Div( void )
{
	// Get APB1 clock divider
	if ( RCC->CFGR0 & RCC_PPRE1_DIV2 )
		return 2;
	else if ( RCC->CFGR0 & RCC_PPRE1_DIV4 )
		return 4;
	else if ( RCC->CFGR0 & RCC_PPRE1_DIV8 )
		return 8;
	else if ( RCC->CFGR0 & RCC_PPRE1_DIV16 )
		return 16;
	else
		return 1; // No division
}
#if TRANSMIT
static int Transmit( const uint8_t *src, size_t size )
{
	int mailbox = -1;

	if ( CAN1->TSTATR & CAN_TSTATR_TME0 )
		mailbox = 0;
	else if ( CAN1->TSTATR & CAN_TSTATR_TME1 )
		mailbox = 1;
	else if ( CAN1->TSTATR & CAN_TSTATR_TME2 )
		mailbox = 2;

	if ( -1 != mailbox )
	{
		// Set data length
		CAN1->sTxMailBox[mailbox].TXMDTR = size & 0x0F;
		// Clear Data
		CAN1->sTxMailBox[mailbox].TXMDLR = 0;
		CAN1->sTxMailBox[mailbox].TXMDHR = 0;

		for ( size_t i = 0; i < size; i++ )
			if ( i < 4 )
				CAN1->sTxMailBox[mailbox].TXMDLR |= ( (uint32_t)src[i] << ( i * 8 ) );
			else
				CAN1->sTxMailBox[mailbox].TXMDHR |= ( (uint32_t)src[i] << ( ( i - 4 ) * 8 ) );

		CAN1->sTxMailBox[mailbox].TXMIR |= CAN_TXMI0R_TXRQ;
	}
	return mailbox;
}

static int MessageSent( int mailbox )
{
	if ( mailbox < 0 || mailbox > 2 ) return 0;

	const uint32_t status = ( CAN1->TSTATR >> ( mailbox * 8 ) ) & 0xFF;

	const int sent = ( status & STATUS_OK ) == STATUS_OK;
	const int mailbox_empty = ( CAN1->TSTATR >> ( 26 + mailbox ) ) & 1;

	return sent && mailbox_empty;
}
#else
static size_t Receive( uint8_t *dst, uint32_t *id, uint8_t fifo )
{
	// Get ID
	if ( CAN_RXMI0R_IDE & CAN1->sFIFOMailBox[fifo].RXMIR )
		*id = ( CAN_RXMI0R_EXID & (uint32_t)CAN1->sFIFOMailBox[fifo].RXMIR ) >> 3;
	else
		*id = ( CAN_RXMI0R_STID & (uint32_t)CAN1->sFIFOMailBox[fifo].RXMIR ) >> 21;

	size_t size = CAN_RXMDT0R_DLC & CAN1->sFIFOMailBox[fifo].RXMDTR;

	for ( size_t i = 0; i < size; i++ )
		if ( i < 4 )
			dst[i] = CAN1->sFIFOMailBox[fifo].RXMDLR >> ( i * 8 );
		else
			dst[i] = CAN1->sFIFOMailBox[fifo].RXMDHR >> ( ( i - 4 ) * 8 );

	// Release the FIFO
	if ( fifo == 0 )
		CAN1->RFIFO0 |= CAN_RFIFO0_RFOM0;
	else
		CAN1->RFIFO1 |= CAN_RFIFO1_RFOM1;

	return size;
}
#endif
