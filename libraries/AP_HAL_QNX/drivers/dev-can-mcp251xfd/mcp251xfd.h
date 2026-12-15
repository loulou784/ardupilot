/*
 * Microchip MCP2517FD / MCP2518FD registers and SPI instructions
 * (datasheet DS20005688, "MCP2517FD External CAN FD Controller with SPI").
 */
#ifndef MCP251XFD_H
#define MCP251XFD_H

/* SPI instructions: 4-bit opcode and 12-bit address */
#define MCP_INSTR_RESET         0x0
#define MCP_INSTR_WRITE         0x2
#define MCP_INSTR_READ          0x3

/* CAN FD controller module SFRs */
#define MCP_C1CON               0x000
#define MCP_C1NBTCFG            0x004
#define MCP_C1DBTCFG            0x008
#define MCP_C1TDC               0x00C
#define MCP_C1TBC               0x010
#define MCP_C1TSCON             0x014
#define MCP_C1VEC               0x018
#define MCP_C1INT               0x01C
#define MCP_C1RXIF              0x020
#define MCP_C1TXIF              0x024
#define MCP_C1RXOVIF            0x028
#define MCP_C1TXATIF            0x02C
#define MCP_C1TXREQ             0x030
#define MCP_C1TREC              0x034
#define MCP_C1BDIAG0            0x038
#define MCP_C1BDIAG1            0x03C
#define MCP_C1FIFOCON(m)        (0x050 + 12 * (m))   /* m = 0 is TXQCON */
#define MCP_C1FIFOSTA(m)        (0x054 + 12 * (m))
#define MCP_C1FIFOUA(m)         (0x058 + 12 * (m))
#define MCP_C1FLTCON(byte)      (0x1D0 + (byte))     /* one byte per filter */
#define MCP_C1FLTOBJ(n)         (0x1F0 + 8 * (n))
#define MCP_C1MASK(n)           (0x1F4 + 8 * (n))

/* message RAM */
#define MCP_RAM_START           0x400
#define MCP_RAM_SIZE            2048

/* MCP251xFD-specific SFRs */
#define MCP_OSC                 0xE00
#define MCP_IOCON               0xE04
#define MCP_CRC                 0xE08
#define MCP_ECCCON              0xE0C
#define MCP_ECCSTAT             0xE10
#define MCP_DEVID               0xE14   /* MCP2518FD only; reads 0 on an MCP2517FD */

/* C1CON */
#define MCP_C1CON_RESET         0x04980760u
#define MCP_C1CON_REQOP_SHIFT   24
#define MCP_C1CON_REQOP_MASK    (7u << 24)
#define MCP_C1CON_OPMOD_SHIFT   21
#define MCP_C1CON_OPMOD_MASK    (7u << 21)
#define MCP_C1CON_TXQEN         (1u << 20)
#define MCP_C1CON_STEF          (1u << 19)
#define MCP_C1CON_RTXAT         (1u << 16)

/* operating modes (REQOP / OPMOD) */
#define MCP_MODE_NORMAL_FD      0
#define MCP_MODE_SLEEP          1
#define MCP_MODE_INT_LOOPBACK   2
#define MCP_MODE_LISTEN_ONLY    3
#define MCP_MODE_CONFIG         4
#define MCP_MODE_EXT_LOOPBACK   5
#define MCP_MODE_NORMAL_CAN20   6
#define MCP_MODE_RESTRICTED     7

/* C1INT: flags in bits 15:0, enables in bits 31:16 */
#define MCP_INT_TXIF            (1u << 0)
#define MCP_INT_RXIF            (1u << 1)
#define MCP_INT_TBCIF           (1u << 2)
#define MCP_INT_MODIF           (1u << 3)
#define MCP_INT_TEFIF           (1u << 4)
#define MCP_INT_ECCIF           (1u << 8)
#define MCP_INT_SPICRCIF        (1u << 9)
#define MCP_INT_TXATIF          (1u << 10)
#define MCP_INT_RXOVIF          (1u << 11)
#define MCP_INT_SERRIF          (1u << 12)
#define MCP_INT_CERRIF          (1u << 13)
#define MCP_INT_WAKIF           (1u << 14)
#define MCP_INT_IVMIF           (1u << 15)
#define MCP_INT_IE(flag)        ((flag) << 16)

/* C1FIFOCONm */
#define MCP_FIFOCON_TFNRFNIE    (1u << 0)
#define MCP_FIFOCON_TFHRFHIE    (1u << 1)
#define MCP_FIFOCON_TFERFFIE    (1u << 2)
#define MCP_FIFOCON_RXOVIE      (1u << 3)
#define MCP_FIFOCON_TXATIE      (1u << 4)
#define MCP_FIFOCON_RXTSEN      (1u << 5)
#define MCP_FIFOCON_RTREN       (1u << 6)
#define MCP_FIFOCON_TXEN        (1u << 7)
#define MCP_FIFOCON_UINC        (1u << 8)
#define MCP_FIFOCON_TXREQ       (1u << 9)
#define MCP_FIFOCON_FRESET      (1u << 10)
#define MCP_FIFOCON_TXPRI(p)    ((uint32_t)(p) << 16)
#define MCP_FIFOCON_TXAT(a)     ((uint32_t)(a) << 21)   /* 3: unlimited retransmissions */
#define MCP_FIFOCON_FSIZE(n)    ((uint32_t)((n) - 1) << 24)
#define MCP_FIFOCON_PLSIZE_8    (0u << 29)

/* C1FIFOSTAm */
#define MCP_FIFOSTA_TFNRFNIF    (1u << 0)   /* TX: not full; RX: not empty */
#define MCP_FIFOSTA_RXOVIF      (1u << 3)

/* C1TREC */
#define MCP_TREC_TXBO           (1u << 21)
#define MCP_TREC_TXBP           (1u << 20)
#define MCP_TREC_RXBP           (1u << 19)
#define MCP_TREC_EWARN          (1u << 16)

/* OSC */
#define MCP_OSC_OSCRDY          (1u << 10)

/* message object header: word 0 (T0/R0) */
#define MCP_OBJ_SID_MASK        0x7FFu
#define MCP_OBJ_EID_SHIFT       11
#define MCP_OBJ_EID_MASK        0x3FFFFu
/* word 1 (T1/R1) */
#define MCP_OBJ_DLC_MASK        0xFu
#define MCP_OBJ_IDE             (1u << 4)
#define MCP_OBJ_RTR             (1u << 5)
#define MCP_OBJ_BRS             (1u << 6)
#define MCP_OBJ_FDF             (1u << 7)
#define MCP_OBJ_SEQ_SHIFT       9

#endif
