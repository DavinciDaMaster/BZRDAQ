#include "can.h"
#include "stdint.h"

// --- GPIO PERIPHERAL DEFINITIONS ---
#define GPIOB_BASE         0x40010C00
#define GPIOB_CRH          (*((volatile uint32_t *)(GPIOB_BASE + 0x04)))

#define AFIO_BASE          0x40010000
#define AFIO_PCFR1         (*((volatile uint32_t *)(AFIO_BASE + 0x00)))

// --- RCC PERIPHERAL DEFINITIONS ---
#define RCC_BASE           0x40021000
#define RCC_APB2PCENR      (*((volatile uint32_t *)(RCC_BASE + 0x18)))
#define RCC_APB1PCENR      (*((volatile uint32_t *)(RCC_BASE + 0x1C)))

#define RCC_APB2Periph_AFIO   (1 << 0)
#define RCC_APB2Periph_GPIOB  (1 << 3)
#define RCC_APB1Periph_CAN1   (1 << 25)

// --- CAN1 PERIPHERAL DEFINITIONS ---
#define CAN1_BASE          0x40006400
#define CAN1_CTLR          (*((volatile uint32_t *)(CAN1_BASE + 0x00)))
#define CAN1_STATR         (*((volatile uint32_t *)(CAN1_BASE + 0x04)))
#define CAN1_TSTATR        (*((volatile uint32_t *)(CAN1_BASE + 0x08)))
#define CAN1_RFIFO0        (*((volatile uint32_t *)(CAN1_BASE + 0x0C)))
#define CAN1_BTIMR         (*((volatile uint32_t *)(CAN1_BASE + 0x1C)))

// Filter Registers
#define CAN1_FCTLR         (*((volatile uint32_t *)(CAN1_BASE + 0x200)))
#define CAN1_FMCFGR        (*((volatile uint32_t *)(CAN1_BASE + 0x204)))
#define CAN1_FSCFGR        (*((volatile uint32_t *)(CAN1_BASE + 0x20C)))
#define CAN1_FAFIFOR       (*((volatile uint32_t *)(CAN1_BASE + 0x214)))
#define CAN1_FWR           (*((volatile uint32_t *)(CAN1_BASE + 0x21C)))
#define CAN1_FR1_0         (*((volatile uint32_t *)(CAN1_BASE + 0x240)))
#define CAN1_FR2_0         (*((volatile uint32_t *)(CAN1_BASE + 0x244)))

// Mailbox Struct Overlay (To keep the pointer math clean)
typedef struct {
    volatile uint32_t TXMIR;
    volatile uint32_t TXMDTR;
    volatile uint32_t TXMDLR;
    volatile uint32_t TXMDHR;
} CAN_TxMailbox_TypeDef;

typedef struct {
    volatile uint32_t RXMIR;
    volatile uint32_t RXMDTR;
    volatile uint32_t RXMDLR;
    volatile uint32_t RXMDHR;
} CAN_RxMailbox_TypeDef;

#define CAN_TX_MBOX((CAN_TxMailbox_TypeDef *)(CAN1_BASE + 0X180))
#define CAN_RX_MBOX((CAN_RxMailbox_TypeDef *)(CAN1_BASE + 0X1B0))


void CAN_Init(void) {
    // 1. Enable Core Clocks
    RCC_APB1PCENR |= (1 << 25); // CAN1
    RCC_APB2PCENR |= (1 << 0);  // AFIO
    // 2. Mapping CAN Channels and 
    // 3. Configuring GPIOs
    #if CAN_REMAP
        // Remap to PB8 (RX) and PB9 (TX)
        RCC_APB2PCENR |= (1 << 3);  // GPIOB
        AFIO_PCFR1 &= ~(3 << 13); 
        AFIO_PCFR1 |=  (2 << 13); 
        
        GPIOB_CRH &= ~(0xFF << 0); 
        GPIOB_CRH |=  (0x4 << 0);  // PB8: Input Floating
        GPIOB_CRH |=  (0xB << 4);  // PB9: AF Push-Pull, 50MHz
    #else
        // Use default PA11 (RX) and PA12 (TX)
        RCC_APB2PCENR |= (1 << 2);  // GPIOA
        GPIOA_CRH &= ~(0xFF << 12);
        GPIOA_CRH |=  (0x4 << 12); // PA11: Input Floating
        GPIOA_CRH |=  (0xB << 16); // PA12: AF Push-Pull, 50MHz
    #endif

    // 4. Enter Initialization Mode
    CAN1_CTLR &= ~(1 << 1); // Clear SLEEP
    CAN1_CTLR |=  (1 << 0); // Set INRQ 
    while (!(CAN1_STATR & (1 << 0))); 

    // 5. Set Baud Rate
    CAN1_BTIMR = BAUD_500kbps;

    // 6. Configure Filter (Accept All)
    CAN1_FCTLR |= (1 << 0);     // Enter filter initialization mode
    CAN1_FWR &= ~(1 << 0);      // Disable Filter 0
    CAN1_FSCFGR |= (1 << 0);    // 32-bit scale for Filter 0
    CAN1_FMCFGR &= ~(1 << 0);   // Mask mode for Filter 0
    CAN1_FR1_0 = 0x00000000;    // ID 0
    CAN1_FR2_0 = 0x00000000;    // Mask 0 (Accept everything)
    CAN1_FAFIFOR &= ~(1 << 0);  // Assign to FIFO 0
    CAN1_FWR |= (1 << 0);       // Enable Filter 0
    CAN1_FCTLR &= ~(1 << 0);    // Exit filter initialization mode

    // 7. Exit initialization mode to start CAN
    CAN1_CTLR &= ~(1 << 0);     // Clear INRQ
    while ((CAN1_STATR & (1 << 0))); // Wait for INAK to clear
}

int8_t CAN_Transmit(const CAN_Frame_TypeDef* msg){
	int8_t mailbox = -1;
	// Find an empty mailbox and denote which one
	if (CAN1_TSTATR & (1<<26)) mailbox = 0;
	else if (CAN1_TSTATR & (1<<27)) mailbox = 1;
	else if (CAN1_TSTATR & (1<<28)) mailbox = 2;
	
	//Write to the empty mailbox as long as one is available
	if (mailbox != -1){
        CAN_TX_MBOX[mailbox].TXMIR = (msg->id << 21); // Set standard 11 bit ID of CAN transmission
        CAN_TX_MBOX[mailbox].TXMDTR = (msg->length << 0); // Set payload length
        CAN_TX_MBOX[mailbox].TXMDLR = (msg->data[0] << 0) | (msg->data[1] << 8) | (msg->data[2] << 16) | (msg->data[3] << 24); // Load lower 4 bytes of payload
        CAN_TX_MBOX[mailbox].TXMDHR = (msg->data[4] << 0) | (msg->data[5] << 8) | (msg->data[6] << 16) | (msg->data[7] << 24); // Load Upper 4 bytes od payload
        CAN_TX_MBOX[mailbox].TXMIR |= (1 << 0); 
    }
    // Return the value of the mailbox that was found empty and used to load and queue for transmission
    return mailbox;
}

uint8_t CAN_Receive(const CAN_Frame_TypeDef* msg){
    if(CAN1_RFIFO0 & 0X03 > 0){
        msg->id = ((CAN_RX_MBOX[0].RXMIR >> 20) & 0XFFC); // Get message ID
        msg->length = (CAN_RX_MBOX[0].RXMDTR & 0x0F); // Get message length
        uint32_t low_Word = (CAN_RX_MBOX[0].RXMDLR); // Store Lower 4 bytes of payload into low_Word
        uint32_t high_Word = (CAN_RX_MBOX[0].RXMDHR);// Store Upper 4 bytes of payload into high_Word
        msg->data[0] = ((low_word >> 0) & 0XFF);
        msg->data[1] = ((low_word >> 8) & 0XFF);
        msg->data[2] = ((low_word >> 16) & 0XFF);
        msg->data[3] = ((low_word >> 24) & 0XFF);
        msg->data[4] = ((high_word >> 0) & 0XFF);
        msg->data[5] = ((high_word >> 8) & 0XFF);
        msg->data[6] = ((high_word >> 16) & 0XFF);
        msg->data[7] = ((high_word >> 24) & 0XFF);
        CAN1_RFIFO0 |= (1 << 5); // Release the FIFO0 data window and allow next in queue to come forward
        
        return 1; // Message was received and read
    }
    return 0; // No message was read
}