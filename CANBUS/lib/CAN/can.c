#include "can.h"
#include <stdio.h>

void CAN_Init(void) {
    // 1. Enable CAN Hardware Clock
    RCC->APB1PCENR |= RCC_APB1Periph_CAN1;
    RCC->APB2PCENR |= RCC_APB2Periph_AFIO;

    // 2. Hardware Pin Setup using ch32fun macros (Proven to work!)
    // Remap CAN1 RX/TX to PB8 and PB9
    AFIO->PCFR1 &= ~(3 << 13); 
    AFIO->PCFR1 |=  (2 << 13); 

    funPinMode(PB8, GPIO_CFGLR_IN_FLOAT);         // RX
    funPinMode(PB9, GPIO_CFGLR_OUT_50Mhz_AF_PP);  // TX

    // 3. WAKE UP THE TRANSCEIVER
    funPinMode(PA4, GPIO_CFGLR_OUT_10Mhz_PP);     // Configure STB Pin
    funDigitalWrite(PA4, FUN_LOW);                // Drive STB LOW to Wake Up
    
    // Give the physical transceiver 1ms to power up
    // Delay_Ms(1);

    // 4. Initialize CAN Peripheral
    CAN1->CTLR &= ~(uint32_t)CAN_CTLR_SLEEP; // Wake up CAN macrocell
    CAN1->CTLR |= CAN_CTLR_INRQ;             // Request Init mode
    CAN1->CTLR &= ~(uint32_t)CAN_CTLR_NART;  // Enable automatic retransmission
    
    CAN1->CTLR |= (1 << 6); // CAN_CTLR_ABOM bit
    
    // Hardware Trap: Wait for Init acknowledgment
    while (!(CAN1->STATR & CAN_STATR_INAK)); 

    // 5. Set 72MHz Baud Rate (Ensure you pick the right one!)
    // --- For 1 Mbps ---
    //CAN1->BTIMR = (0 << 24) | (1 << 20) | (8 << 16) | 5; 
    
    // --- For 500 kbps (Uncomment if needed instead) ---
    CAN1->BTIMR = (0 << 24) | (2 << 20) | (11 << 16) | 8; 

   // 6. Setup Receive Filter (ACCEPT EVERYTHING FOR DEBUGGING)
    CAN1->FCTLR |= FCTLR_FINIT; 
    
    CAN1->sFilterRegister[0].FR1 = 0x00000000;
    CAN1->sFilterRegister[0].FR2 = 0x00000000; // Mask of 0 = Ignore filtering 
    
    CAN1->FAFIFOR &= ~(1 << 0); 
    CAN1->FMCFGR  &= ~(1 << 0); 
    CAN1->FSCFGR  |=  (1 << 0); 
    CAN1->FWR     |=  (1 << 0); 
    CAN1->FCTLR   &= ~FCTLR_FINIT;
    // // 6. Setup Receive Filter (Strictly accept ONLY the Master Sync Pulse)
    // CAN1->FCTLR |= FCTLR_FINIT; 
    
    // CAN1->sFilterRegister[0].FR1 = (SYNC_PULSE << 21);
    // CAN1->sFilterRegister[0].FR2 = 0xFFFFFFFF; 
    
    // CAN1->FAFIFOR &= ~(1 << 0); // Assign Filter 0 to FIFO 0
    // CAN1->FMCFGR  &= ~(1 << 0); // Set Filter 0 to Mask Mode
    // CAN1->FSCFGR  |=  (1 << 0); // Set Filter 0 to 32-bit scale
    // CAN1->FWR     |=  (1 << 0); // Enable Filter 0
    // CAN1->FCTLR   &= ~FCTLR_FINIT; 

    // 7. ENABLE HARDWARE INTERRUPTS
    CAN1->INTENR |= CAN_INTENR_FMPIE0;
    NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);

    // 8. Exit Init Mode and go live
    CAN1->CTLR &= ~(uint32_t)CAN_CTLR_INRQ;
    while (CAN1->STATR & CAN_STATR_INAK); 
}

int CAN_Transmit(CAN_Frame_TypeDef *frame) {
    int mailbox = -1;

    // Find an empty transmission mailbox
    if      (CAN1->TSTATR & CAN_TSTATR_TME0) mailbox = 0;
    else if (CAN1->TSTATR & CAN_TSTATR_TME1) mailbox = 1;
    else if (CAN1->TSTATR & CAN_TSTATR_TME2) mailbox = 2;

    if (mailbox != -1) {
        // Clear old data and set length
        CAN1->sTxMailBox[mailbox].TXMDTR = frame->length & 0x0F;
        CAN1->sTxMailBox[mailbox].TXMDLR = 0;
        CAN1->sTxMailBox[mailbox].TXMDHR = 0;

        // Load standard 11-bit ID
        CAN1->sTxMailBox[mailbox].TXMIR = (frame->id << 21) & CAN_TXMI0R_STID;

        // Load Payload
        for (size_t i = 0; i < frame->length; i++) {
            if (i < 4) CAN1->sTxMailBox[mailbox].TXMDLR |= ((uint32_t)frame->data[i] << (i * 8));
            else       CAN1->sTxMailBox[mailbox].TXMDHR |= ((uint32_t)frame->data[i] << ((i - 4) * 8));
        }

        // Request Transmission
        CAN1->sTxMailBox[mailbox].TXMIR |= CAN_TXMI0R_TXRQ;
    }
    return mailbox;
}

size_t CAN_Receive(uint8_t *dst, uint32_t *id, uint8_t fifo) {
    // 1. Safely Extract the ID (Check if it's Extended or Standard)
    if (CAN1->sFIFOMailBox[fifo].RXMIR & CAN_RXMI0R_IDE) {
        *id = (CAN1->sFIFOMailBox[fifo].RXMIR & CAN_RXMI0R_EXID) >> 3; // 29-bit
    } else {
        *id = (CAN1->sFIFOMailBox[fifo].RXMIR & CAN_RXMI0R_STID) >> 21; // 11-bit
    }

    // 2. Extract Data Length
    size_t size = CAN_RXMDT0R_DLC & CAN1->sFIFOMailBox[fifo].RXMDTR;

    // 3. Extract Payload
    for (size_t i = 0; i < size; i++) {
        if (i < 4) dst[i] = CAN1->sFIFOMailBox[fifo].RXMDLR >> (i * 8);
        else       dst[i] = CAN1->sFIFOMailBox[fifo].RXMDHR >> ((i - 4) * 8);
    }

    // 4. THIS PREVENTS THE FREEZE: Release the hardware FIFO mailbox
    if (fifo == 0) CAN1->RFIFO0 |= CAN_RFIFO0_RFOM0;
    else           CAN1->RFIFO1 |= CAN_RFIFO1_RFOM1;

    return size;
}

// #include "can.h"
// #include "timer.h"


// // --- GPIO PERIPHERAL DEFINITIONS ---
// #define GPIOA_BASE         0x40010800
// #define GPIOA_CRL          (*((volatile uint32_t *)(GPIOA_BASE + 0x00)))
// #define GPIOA_BSHR         (*((volatile uint32_t *)(GPIOA_BASE + 0x10)))
// #define GPIOB_BASE         0x40010C00
// #define GPIOB_CRH          (*((volatile uint32_t *)(GPIOB_BASE + 0x04)))
// #define GPIOB_BSHR         (*((volatile uint32_t *)(GPIOB_BASE + 0x10))) 

// #define AFIO_BASE          0x40010000
// #define AFIO_PCFR1         (*((volatile uint32_t *)(AFIO_BASE + 0x04)))

// // --- RCC PERIPHERAL DEFINITIONS ---
// #define RCC_BASE           0x40021000
// #define RCC_APB2PCENR      (*((volatile uint32_t *)(RCC_BASE + 0x18)))
// #define RCC_APB1PCENR      (*((volatile uint32_t *)(RCC_BASE + 0x1C)))

// #define RCC_APB2Periph_AFIO   (1 << 0)
// #define RCC_APB2Periph_GPIOB  (1 << 3)
// #define RCC_APB2Periph_GPIOA  (1 << 2)
// #define RCC_APB1Periph_CAN1   (1 << 25)

// // --- CAN1 PERIPHERAL DEFINITIONS ---
// #define CAN1_BASE          0x40006400
// #define CAN1_CTLR          (*((volatile uint32_t *)(CAN1_BASE + 0x00)))
// #define CAN1_STATR         (*((volatile uint32_t *)(CAN1_BASE + 0x04)))
// #define CAN1_TSTATR        (*((volatile uint32_t *)(CAN1_BASE + 0x08)))
// #define CAN1_RFIFO0        (*((volatile uint32_t *)(CAN1_BASE + 0x0C)))
// #define CAN1_RFIFO1        (*((volatile uint32_t *)(CAN1_BASE + 0x10)))
// #define CAN1_IER           (*((volatile uint32_t *)(CAN1_BASE + 0x14)))
// #define CAN1_BTIMR         (*((volatile uint32_t *)(CAN1_BASE + 0x1C)))

// // Filter Registers
// #define CAN1_FCTLR         (*((volatile uint32_t *)(CAN1_BASE + 0x200)))
// #define CAN1_FMCFGR        (*((volatile uint32_t *)(CAN1_BASE + 0x204)))
// #define CAN1_FSCFGR        (*((volatile uint32_t *)(CAN1_BASE + 0x20C)))
// #define CAN1_FAFIFOR       (*((volatile uint32_t *)(CAN1_BASE + 0x214)))
// #define CAN1_FWR           (*((volatile uint32_t *)(CAN1_BASE + 0x21C)))
// #define CAN1_FR1_0         (*((volatile uint32_t *)(CAN1_BASE + 0x240)))
// #define CAN1_FR2_0         (*((volatile uint32_t *)(CAN1_BASE + 0x244)))

// // CAN Transceiver STB pin
// #define STDBY_PIN       4
// // Mailbox Struct Overlay (To keep the pointer math clean)
// typedef struct {
//     volatile uint32_t TXMIR;
//     volatile uint32_t TXMDTR;
//     volatile uint32_t TXMDLR;
//     volatile uint32_t TXMDHR;
// } CAN_TxMailbox_TypeDef;

// typedef struct {
//     volatile uint32_t RXMIR;
//     volatile uint32_t RXMDTR;
//     volatile uint32_t RXMDLR;
//     volatile uint32_t RXMDHR;
// } CAN_RxMailbox_TypeDef;

// #define CAN_TX_MBOX ((CAN_TxMailbox_TypeDef *)(CAN1_BASE + 0X180))
// #define CAN_RX_MBOX ((CAN_RxMailbox_TypeDef *)(CAN1_BASE + 0X1B0))

// static uint32_t tx_mailbox_timestamp[3] = {0, 0, 0}; // Store timestamps for each of the 3 mailboxes 

// void CAN_Init(void) {
//     // 1. Enable Core Clocks
//     RCC_APB1PCENR |= (1 << 25); // CAN1
//     RCC_APB2PCENR |= (1 << 0);  // AFIO
//     RCC_APB2PCENR |= (1 << 2);  // GPIOA
//     // 2. Mapping CAN Channels and 
//     // 3. Configuring GPIOs
//     #if CAN_REMAP
//         // Remap to PB8 (RX) and PB9 (TX)
//         RCC_APB2PCENR |= (1 << 3);  // GPIOB
//         AFIO_PCFR1 &= ~(3 << 13); 
//         AFIO_PCFR1 |=  (2 << 13); 
        
//         GPIOB_CRH &= ~(0xFF << 0); 
//         GPIOB_CRH |=  (0x8 << 0);  // PB8: Input Floating
//         GPIOB_CRH |=  (0xB << 4);  // PB9: AF Push-Pull, 50MHz
//     #else
//         // Use default PA11 (RX) and PA12 (TX)
//         GPIOA_CRH &= ~(0xFF << 12);
//         GPIOA_CRH |=  (0x4 << 12); // PA11: Input Floating
//         GPIOA_CRH |=  (0xB << 16); // PA12: AF Push-Pull, 50MHz
//     #endif
//     GPIOA_CRL &= ~(0xF << 4*4); // Clear PA4 configuration
//     GPIOA_CRL |=  (0x3 << 4*4); // PA4: Push-Pull Output, 50MHz
//     GPIOA_BSHR = (1UL << (STDBY_PIN + 16)); // Drive PA4 LOW to enter Normal Operating Mode

//     // 4. Enter Initialization Mode
//     CAN1_CTLR &= ~(1 << 1); // Clear SLEEP
//     CAN1_CTLR |=  (1 << 0); // Set INRQ 
//     while (!(CAN1_STATR & (1 << 0))); 

//     // 5. Set Baud Rate
//     CAN1_BTIMR = BAUD_500kbps;

//     // 6. Configure filters for FIFOs
//     /* (Accept All)
//     CAN1_FCTLR |= (1 << 0);     // Enter filter initialization mode
//     CAN1_FWR &= ~(1 << 0);      // Disable Filter 0
//     CAN1_FSCFGR |= (1 << 0);    // 32-bit scale for Filter 0 
//     CAN1_FMCFGR &= ~(1 << 0);   // Mask mode for Filter 0
//     CAN1_FR1_0 = 0x00000000;    // ID 0
//     CAN1_FR2_0 = 0x00000000;    // Mask 0 (Accept everything)
//     CAN1_FAFIFOR &= ~(1 << 0);  // Assign to FIFO 0
//     CAN1_FWR |= (1 << 0);       // Enable Filter 0
//     CAN1_FCTLR &= ~(1 << 0);    // Exit filter initialization mode
//     */
//     // (Sync pulse and Secondary node filter)
//     CAN1_FCTLR |= (1 << 0); // Enter Filter Initialization Mode
//     CAN1_FWR &= ~( (1 << 0) | (1 << 1)); // Disable Filters 0 and 1 before modifying
//     CAN1_FSCFGR |= (1 << 0) | (1 << 1); // Set both filters to 32-bit single-ID scale
//     CAN1_FMCFGR &= ~( (1 << 0) | (1 << 1) ); // Set both filters to Mask mode (0)

//     // --- FILTER 0: The Sync Pulse ---
//     CAN1_FR1_0 = (SYNC_PULSE << 21);  
//     CAN1_FR2_0 = (0x7FF << 21); // Exact match mask
//     CAN1_FAFIFOR &= ~(1 << 0);  // Assign Filter 0 to FIFO 0 (0 = FIFO 0)
//     CAN1_FWR |= (1 << 0); // Enable filter 0 
    
//     #if ENABLE_SENSOR_FUSION
//     // --- FILTER 1: Secondary node ---
//     // (Assume we defined the secondary node as WHEEL_SPEED)
//     CAN1_FR1_1 = (WHEEL_SPEED << 21);  
//     CAN1_FR2_1 = (0x7FF << 21); // Exact match mask
//     CAN1_FAFIFOR |= (1 << 1); // Assign Filter 1 to FIFO 1 (1 = FIFO 1)
//     CAN1_FWR |= (1 << 1); // Enable filter 1 
//     #endif

//     CAN1_IER |= (1 << 1); // FMPIE0: Enable FIFO 0 Message Pending Interrupt
//     // 7. Exit initialization mode to start CAN
//     CAN1_CTLR &= ~(1 << 0);     // Clear INRQ
//     while ((CAN1_STATR & (1 << 0))); // Wait for INAK to clear
//     // 8. Configure Interrupts in CAN Peripheral and Core NVIC
    
//     // Directly set Bit 20 in the PFIC Interrupt Enable Register (IENR0 at 0xE000E100)
//     *((volatile uint32_t *)0xE000E100) |= (1 << 20);    

//     #if ENABLE_SENSOR_FUSION
//         CAN1_IER |= (1 << 4); // FMPIE1: Enable FIFO 1 Message Pending Interrupt (Bit 4)
//         PFIC_EnableIRQ(CAN1_RX1_IRQn);
//     #endif
// }

// int8_t CAN_Transmit(const CAN_Frame_TypeDef* msg){
// 	int8_t mailbox = -1;
    
// 	// Find an empty mailbox and denote which one
// 	if (CAN1_TSTATR & (1<<26)) mailbox = 0;
// 	else if (CAN1_TSTATR & (1<<27)) mailbox = 1;
// 	else if (CAN1_TSTATR & (1<<28)) mailbox = 2;
	
// 	//Write to the empty mailbox as long as one is available
// 	if (mailbox != -1){
//         CAN_TX_MBOX[mailbox].TXMIR = (msg->id << 21); // Set standard 11 bit ID of CAN transmission
//         CAN_TX_MBOX[mailbox].TXMDTR = (msg->length << 0); // Set payload length
//         CAN_TX_MBOX[mailbox].TXMDLR = (msg->data[0] << 0) | (msg->data[1] << 8) | (msg->data[2] << 16) | (msg->data[3] << 24); // Load lower 4 bytes of payload
//         CAN_TX_MBOX[mailbox].TXMDHR = (msg->data[4] << 0) | (msg->data[5] << 8) | (msg->data[6] << 16) | (msg->data[7] << 24); // Load Upper 4 bytes od payload
//         CAN_TX_MBOX[mailbox].TXMIR |= (1 << 0); // Set the TXRQ bit to request transmission

//         tx_mailbox_timestamp[mailbox] = millis(); // Store the timestamp of when this mailbox was used to initiate a transmission

//     }
//     // Return the value of the mailbox that was found empty and used to load and queue for transmission
//     return mailbox;
// }

// uint8_t CAN_Receive(CAN_Frame_TypeDef* msg, uint8_t fifo_num){
//     volatile uint32_t* rfifo_reg;
//     uint8_t mbox_index;
//     if(fifo_num == 0){
//         rfifo_reg = &CAN1_RFIFO0;
//         mbox_index = 0;
//     } else if (fifo_num == 1){
//         rfifo_reg = &CAN1_RFIFO1;
//         mbox_index = 1;
//     } else{
//         return 0; // Invalid FIFO
//     }
//     // Check if corresponding FIFO has any messages in queue
//     if((*rfifo_reg & 0x03) > 0){
//         msg->id = ((CAN_RX_MBOX[mbox_index].RXMIR >> 21) & 0X7FF); // Get message ID
//         msg->length = (CAN_RX_MBOX[mbox_index].RXMDTR & 0x0F); // Get message length
//         uint32_t low_word = (CAN_RX_MBOX[mbox_index].RXMDLR); // Store Lower 4 bytes of payload into low_Word
//         uint32_t high_word = (CAN_RX_MBOX[mbox_index].RXMDHR);// Store Upper 4 bytes of payload into high_Word
//         msg->data[0] = ((low_word >> 0) & 0XFF);
//         msg->data[1] = ((low_word >> 8) & 0XFF);
//         msg->data[2] = ((low_word >> 16) & 0XFF);
//         msg->data[3] = ((low_word >> 24) & 0XFF);
//         msg->data[4] = ((high_word >> 0) & 0XFF);
//         msg->data[5] = ((high_word >> 8) & 0XFF);
//         msg->data[6] = ((high_word >> 16) & 0XFF);
//         msg->data[7] = ((high_word >> 24) & 0XFF);
        
//         *rfifo_reg |= (1 << 5); // Release the FIFO data window and allow next in queue to come forward from whichever FIFO was used
        
//         return 1; // Message was received and read
//     }
//     return 0; // No message was read
// }

// uint8_t CAN_Prune_Mailboxes(uint32_t timeout_ms) {
//     uint32_t current_time = millis();
//     uint8_t aborted_count = 0;
    
//     // Check all 3 hardware transmit mailboxes
//     for (uint8_t i = 0; i < 3; i++) {
//         // Check Transmit Mailbox Empty bit (TME0 = bit 26, TME1 = bit 27, TME2 = bit 28)
//         // If the bit is 0, the mailbox is FULL and actively fighting for arbitration on the bus
//         uint8_t is_mailbox_full = !(CAN1_TSTATR & (1 << (26 + i)));
        
//         if (is_mailbox_full) {
//             // Has this frame been trapped in arbitration longer than our allowed window?
//             if ((current_time - tx_mailbox_timestamp[i]) >= timeout_ms) {
                
//                 // FORCE ABORT: Write '1' to ABRQx (Bit 7 for MBOX0, Bit 15 for MBOX1, Bit 23 for MBOX2)
//                 CAN1_TSTATR |= (1 << (7 + (i * 8)));
//                 aborted_count++;
//             }
//         }
//     }
//     return aborted_count;
// }
// //5. Setup Receive Filter (Accept ALL messages into FIFO 0)
//     CAN1->FCTLR |= FCTLR_FINIT; 
//     CAN1->sFilterRegister[0].FR1 = 0x0;
//     CAN1->sFilterRegister[0].FR2 = 0x0; 
//     CAN1->FAFIFOR = (0 << 0); // Assign to FIFO 0
//     CAN1->FMCFGR  = (0 << 0); // Mask mode
//     CAN1->FSCFGR  = (1 << 0); // 32-bit scale
//     CAN1->FWR     = (1 << 0); // Enable filter 0
//     CAN1->FCTLR &= ~FCTLR_FINIT; 