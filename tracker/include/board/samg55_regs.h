#ifndef LIGHTROOM_SAMG55_REGS_H
#define LIGHTROOM_SAMG55_REGS_H

#include <stdint.h>

/* Cortex-M4 Core Registers */
#define SCB_VTOR           (*(volatile uint32_t *)0xE000ED08u)
#define SCB_AIRCR          (*(volatile uint32_t *)0xE000ED0Cu)
#define SCB_CPACR          (*(volatile uint32_t *)0xE000ED88u)
#define SCB_CFSR           (*(volatile uint32_t *)0xE000ED28u)
#define SCB_HFSR           (*(volatile uint32_t *)0xE000ED2Cu)
#define SCB_MMFAR          (*(volatile uint32_t *)0xE000ED34u)
#define SCB_BFAR           (*(volatile uint32_t *)0xE000ED38u)
#define SCB_SHCSR          (*(volatile uint32_t *)0xE000ED24u)
#define SYST_CSR           (*(volatile uint32_t *)0xE000E010u)
#define SYST_RVR           (*(volatile uint32_t *)0xE000E014u)
#define SYST_CVR           (*(volatile uint32_t *)0xE000E018u)
#define NVIC_ISER(n)       (*(volatile uint32_t *)(0xE000E100u + 4u * (n)))
#define NVIC_ICER(n)       (*(volatile uint32_t *)(0xE000E180u + 4u * (n)))
#define NVIC_ISPR(n)       (*(volatile uint32_t *)(0xE000E200u + 4u * (n)))
#define NVIC_ICPR(n)       (*(volatile uint32_t *)(0xE000E280u + 4u * (n)))
#define NVIC_IPR(n)        (*(volatile uint8_t  *)(0xE000E400u + (n)))

/* SAMG55 Peripheral IDs (also IRQ numbers) */
#define ID_SUPC            0u
#define ID_RSTC            1u
#define ID_RTC             2u
#define ID_RTT             3u
#define ID_WDT             4u
#define ID_PMC             5u
#define ID_EFC             6u
#define ID_FLEXCOM7        7u
#define ID_FLEXCOM0        8u
#define ID_FLEXCOM1        9u
#define ID_PIOA            11u
#define ID_PIOB            12u
#define ID_FLEXCOM2        14u
#define ID_FLEXCOM3        19u
#define ID_FLEXCOM4        20u
#define ID_FLEXCOM5        21u
#define ID_FLEXCOM6        22u
#define ID_TC0             23u
#define ID_TC1             24u
#define ID_TC2             25u
#define ID_TC3             26u
#define ID_TC4             27u
#define ID_TC5             28u
#define ID_ADC             29u
#define ID_UDP             48u

/* Peripheral Base Addresses */
#define FLEXCOM5_BASE      0x40008000u
#define FLEXCOM0_BASE      0x4000C000u
#define TC0_BASE           0x40010000u
#define TC1_BASE           0x40014000u
#define FLEXCOM3_BASE      0x40018000u
#define FLEXCOM4_BASE      0x4001C000u
#define FLEXCOM1_BASE      0x40020000u
#define FLEXCOM2_BASE      0x40024000u
#define FLEXCOM7_BASE      0x40034000u
#define FLEXCOM6_BASE      0x40040000u
#define UDP_BASE           0x40044000u
#define MATRIX_BASE        0x400E0200u
#define PMC_BASE           0x400E0400u
#define CHIPID_BASE        0x400E0600u
#define EFC_BASE           0x400E0A00u
#define PIOA_BASE          0x400E0E00u
#define PIOB_BASE          0x400E1000u
#define RSTC_BASE          0x400E1400u
#define SUPC_BASE          0x400E1410u
#define RTT_BASE           0x400E1430u
#define WDT_BASE           0x400E1450u

/* PMC (Power Management Controller) */
typedef struct {
    volatile uint32_t SCER;      /* 0x00 */
    volatile uint32_t SCDR;      /* 0x04 */
    volatile uint32_t SCSR;      /* 0x08 */
    uint32_t          _r0;
    volatile uint32_t PCER0;     /* 0x10 */
    volatile uint32_t PCDR0;     /* 0x14 */
    volatile uint32_t PCSR0;     /* 0x18 */
    uint32_t          _r1;
    volatile uint32_t CKGR_MOR;  /* 0x20 */
    volatile uint32_t CKGR_MCFR; /* 0x24 */
    volatile uint32_t CKGR_PLLAR;/* 0x28 */
    volatile uint32_t CKGR_PLLBR;/* 0x2C */
    volatile uint32_t MCKR;      /* 0x30 */
    uint32_t          _r2;
    volatile uint32_t USB;       /* 0x38 */
    uint32_t          _r3;
    volatile uint32_t PCK[8];    /* 0x40..0x5C */
    volatile uint32_t IER;       /* 0x60 */
    volatile uint32_t IDR;       /* 0x64 */
    volatile uint32_t SR;        /* 0x68 */
    volatile uint32_t IMR;       /* 0x6C */
    uint32_t          _r4[36];
    volatile uint32_t PCER1;     /* 0x100 */
    volatile uint32_t PCDR1;     /* 0x104 */
    volatile uint32_t PCSR1;     /* 0x108 */
} sam_pmc_t;
#define PMC ((sam_pmc_t *)PMC_BASE)

/* EFC (Embedded Flash Controller) */
typedef struct {
    volatile uint32_t FMR;  /* 0x00 */
    volatile uint32_t FCR;  /* 0x04 */
    volatile uint32_t FSR;  /* 0x08 */
    volatile uint32_t FRR;  /* 0x0C */
} sam_efc_t;
#define EFC ((sam_efc_t *)EFC_BASE)

/* RSTC (Reset Controller) */
typedef struct {
    volatile uint32_t CR;   /* 0x00: KEY 0xA5 << 24 | PROCRST(bit0) | EXTRST(bit3) */
    volatile uint32_t SR;   /* 0x04: RSTTYP[10:8], NRSTL(bit16), SRCMP(bit17) */
    volatile uint32_t MR;   /* 0x08 */
} sam_rstc_t;
#define RSTC ((sam_rstc_t *)RSTC_BASE)
#define RSTC_RSTTYP(sr)    (((sr) >> 8) & 7u)
#define RSTC_TYPE_GENERAL  0u  /* first power-up */
#define RSTC_TYPE_BACKUP   1u  /* wake-up from backup mode */
#define RSTC_TYPE_WDT      2u  /* watchdog fault */
#define RSTC_TYPE_SOFT     3u  /* software reset (RSTC_CR) */
#define RSTC_TYPE_USER     4u  /* NRST pin */

/* GPBR: 8 x 32-bit general purpose backup registers, survive every reset except power loss.
 * GPBR0..3 carry the Watchman bootloader request; GPBR4..7 are used by Lightroom. */
#define GPBR_BASE          0x400E1490u
#define SAM_GPBR(n)        (*(volatile uint32_t *)(GPBR_BASE + 4u * (n)))

/* WDT */
#define WDT_MR_WDV(v)      ((uint32_t)(v) & 0xFFFu)
#define WDT_MR_WDFIEN      (1u << 12)
#define WDT_MR_WDRSTEN     (1u << 13)
#define WDT_MR_WDDIS       (1u << 15)
#define WDT_MR_WDD(v)      (((uint32_t)(v) & 0xFFFu) << 16)
#define WDT_MR_WDDBGHLT    (1u << 28)
#define WDT_MR_WDIDLEHLT   (1u << 29)
typedef struct {
    volatile uint32_t CR;
    volatile uint32_t MR;
    volatile uint32_t SR;
} sam_wdt_t;
#define WDT ((sam_wdt_t *)WDT_BASE)

/* SUPC */
typedef struct {
    volatile uint32_t CR;
    volatile uint32_t SMMR;
    volatile uint32_t MR;
    volatile uint32_t WUMR;
    volatile uint32_t WUIR;
    volatile uint32_t SR;
} sam_supc_t;
#define SUPC ((sam_supc_t *)SUPC_BASE)

/* PIO */
typedef struct {
    volatile uint32_t PER;      /* 0x00 */
    volatile uint32_t PDR;      /* 0x04 */
    volatile uint32_t PSR;      /* 0x08 */
    uint32_t          _r0;
    volatile uint32_t OER;      /* 0x10 */
    volatile uint32_t ODR;      /* 0x14 */
    volatile uint32_t OSR;      /* 0x18 */
    uint32_t          _r1;
    volatile uint32_t IFER;     /* 0x20 */
    volatile uint32_t IFDR;     /* 0x24 */
    volatile uint32_t IFSR;     /* 0x28 */
    uint32_t          _r2;
    volatile uint32_t SODR;     /* 0x30 */
    volatile uint32_t CODR;     /* 0x34 */
    volatile uint32_t ODSR;     /* 0x38 */
    volatile uint32_t PDSR;     /* 0x3C */
    volatile uint32_t IER;      /* 0x40 */
    volatile uint32_t IDR;      /* 0x44 */
    volatile uint32_t IMR;      /* 0x48 */
    volatile uint32_t ISR;      /* 0x4C */
    volatile uint32_t MDER;     /* 0x50 */
    volatile uint32_t MDDR;     /* 0x54 */
    volatile uint32_t MDSR;     /* 0x58 */
    uint32_t          _r3;
    volatile uint32_t PUDR;     /* 0x60 */
    volatile uint32_t PUER;     /* 0x64 */
    volatile uint32_t PUSR;     /* 0x68 */
    uint32_t          _r4;
    volatile uint32_t ABCDSR[2];/* 0x70, 0x74 */
    uint32_t          _r5[6];
    volatile uint32_t PPDDR;    /* 0x90 */
    volatile uint32_t PPDER;    /* 0x94 */
    volatile uint32_t PPDSR;    /* 0x98 */
    uint32_t          _r6[5];
    volatile uint32_t AIMER;    /* 0xB0 */
    volatile uint32_t AIMDR;    /* 0xB4 */
    volatile uint32_t AIMMR;    /* 0xB8 */
    uint32_t          _r7;
    volatile uint32_t ESR;      /* 0xC0 */
    volatile uint32_t LSR;      /* 0xC4 */
    volatile uint32_t ELSR;     /* 0xC8 */
    uint32_t          _r8;
    volatile uint32_t FELLSR;   /* 0xD0 */
    volatile uint32_t REHLSR;   /* 0xD4 */
    volatile uint32_t FRLHSR;   /* 0xD8 */
} sam_pio_t;
#define PIOA ((sam_pio_t *)PIOA_BASE)
#define PIOB ((sam_pio_t *)PIOB_BASE)

/* FLEXCOM operating mode register (+0x00) */
#define FLEXCOM_MR(base)   (*(volatile uint32_t *)((base) + 0x00u))
#define FLEXCOM_MR_USART   1u
#define FLEXCOM_MR_SPI     2u
#define FLEXCOM_MR_TWI     3u

/* FLEXCOM USART (+0x200) */
typedef struct {
    volatile uint32_t CR;   /* 0x00 */
    volatile uint32_t MR;   /* 0x04 */
    volatile uint32_t IER;  /* 0x08 */
    volatile uint32_t IDR;  /* 0x0C */
    volatile uint32_t IMR;  /* 0x10 */
    volatile uint32_t CSR;  /* 0x14 */
    volatile uint32_t RHR;  /* 0x18 */
    volatile uint32_t THR;  /* 0x1C */
    volatile uint32_t BRGR; /* 0x20 */
} sam_usart_t;
#define USART0 ((sam_usart_t *)(FLEXCOM0_BASE + 0x200u))

/* FLEXCOM SPI (+0x400) */
typedef struct {
    volatile uint32_t CR;     /* 0x00 */
    volatile uint32_t MR;     /* 0x04 */
    volatile uint32_t RDR;    /* 0x08 */
    volatile uint32_t TDR;    /* 0x0C */
    volatile uint32_t SR;     /* 0x10 */
    volatile uint32_t IER;    /* 0x14 */
    volatile uint32_t IDR;    /* 0x18 */
    volatile uint32_t IMR;    /* 0x1C */
    uint32_t          _r0[4];
    volatile uint32_t CSR[4]; /* 0x30..0x3C */
} sam_spi_t;
#define SPI3 ((sam_spi_t *)(FLEXCOM3_BASE + 0x400u))
#define SPI5 ((sam_spi_t *)(FLEXCOM5_BASE + 0x400u))

/* FLEXCOM TWI (+0x600) */
typedef struct {
    volatile uint32_t CR;    /* 0x00 */
    volatile uint32_t MMR;   /* 0x04 */
    volatile uint32_t SMR;   /* 0x08 */
    volatile uint32_t IADR;  /* 0x0C */
    volatile uint32_t CWGR;  /* 0x10 */
    uint32_t          _r0[3];
    volatile uint32_t SR;    /* 0x20 */
    volatile uint32_t IER;   /* 0x24 */
    volatile uint32_t IDR;   /* 0x28 */
    volatile uint32_t IMR;   /* 0x2C */
    volatile uint32_t RHR;   /* 0x30 */
    volatile uint32_t THR;   /* 0x34 */
} sam_twi_t;
#define TWI2 ((sam_twi_t *)(FLEXCOM2_BASE + 0x600u))

/* TC (Timer Counter Channel) */
typedef struct {
    volatile uint32_t CCR;  /* 0x00 */
    volatile uint32_t CMR;  /* 0x04 */
    volatile uint32_t SMMR; /* 0x08 */
    uint32_t          _r0;
    volatile uint32_t CV;   /* 0x10 */
    volatile uint32_t RA;   /* 0x14 */
    volatile uint32_t RB;   /* 0x18 */
    volatile uint32_t RC;   /* 0x1C */
    volatile uint32_t SR;   /* 0x20 */
    volatile uint32_t IER;  /* 0x24 */
    volatile uint32_t IDR;  /* 0x28 */
    volatile uint32_t IMR;  /* 0x2C */
    uint32_t          _r1[4];
} sam_tc_ch_t;
#define TC0_CH(n) ((sam_tc_ch_t *)(TC0_BASE + 0x40u * (n)))

/* UDP (USB Full-Speed Device Port) */
typedef struct {
    volatile uint32_t FRM_NUM;   /* 0x00 */
    volatile uint32_t GLB_STAT;  /* 0x04 */
    volatile uint32_t FADDR;     /* 0x08 */
    uint32_t          _r0;
    volatile uint32_t IER;       /* 0x10 */
    volatile uint32_t IDR;       /* 0x14 */
    volatile uint32_t IMR;       /* 0x18 */
    volatile uint32_t ISR;       /* 0x1C */
    volatile uint32_t ICR;       /* 0x20 */
    uint32_t          _r1;
    volatile uint32_t RST_EP;    /* 0x28 */
    uint32_t          _r2;
    volatile uint32_t CSR[6];    /* 0x30..0x44 */
    uint32_t          _r3[2];
    volatile uint32_t FDR[6];    /* 0x50..0x64 */
    uint32_t          _r4[3];
    volatile uint32_t TXVC;      /* 0x74 */
} sam_udp_t;
#define UDP ((sam_udp_t *)UDP_BASE)

static inline void nvic_enable_irq(uint32_t irq) {
    NVIC_ISER(irq >> 5) = (1u << (irq & 31u));
}

static inline void nvic_disable_irq(uint32_t irq) {
    NVIC_ICER(irq >> 5) = (1u << (irq & 31u));
}

#endif /* LIGHTROOM_SAMG55_REGS_H */
