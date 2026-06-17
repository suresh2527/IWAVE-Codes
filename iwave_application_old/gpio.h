/*
 * gpio.h
 *
 *  Created on: Jul 21, 2020
 *      Author: srinivasa.santosh, anand bhavikatti
 *
 * ============================================================================
 * FIXES APPLIED
 * ============================================================================
 *
 * TODO-1 (gpio.c L89) — read() advances file offset; every call after the
 *        first returns 0 bytes because the fd is positioned at EOF.
 *        FIX: All reads now use pread(fd, buf, 2, 0).  pread() always reads
 *        from byte offset 0, never moves the file position, so repeated
 *        calls on the same open fd always return the current pin state.
 *
 * TODO-2 (gpio.c L56,60) — write(fd,"1",2) writes '1' + '\0' (NUL byte).
 *        The standard sysfs format is "1\n".  Some AXI GPIO kernel drivers
 *        reject the NUL byte and the write silently fails.
 *        FIX: write(fd, "1\n", 2) / write(fd, "0\n", 2).
 *
 * TODO-3 (gpio.c L46-48) — Gpio_SetPinValue() computed get_gpio_chip_number()
 *        but the result was never used; the function ALWAYS wrote to the
 *        gpio_init_out[] array regardless of which chip was requested.
 *        Calling Gpio_SetPinValue(DESEZ_CHIP,...) silently drove OUT pins.
 *        FIX: chip is selected by strcmp() against OUT_CHIP / DESEZ_CHIP.
 *
 * TODO-4 (gpio.c L79-90) — Gpio_ReadPinValue() used hardcoded chip base
 *        numbers (459, 492, 487) in a switch statement.  These numbers come
 *        from the kernel GPIO numbering subsystem and change with kernel
 *        version, device-tree, and GPIO probe order.
 *        FIX: chip is selected by strcmp() against the path string constants.
 *
 * TODO-5 (gpio.c L117-120) — Gpio_ReadIP() multiplied raw sysfs ASCII bytes
 *        ('0'=0x30, '1'=0x31) by the bit-weight constants.  0x30*1 = 48,
 *        so the Nest ID and IP address were always wrong.
 *        FIX: convert with (byte - '0') before arithmetic.  Isolated in
 *        the new gpio_read_nest_id() function.
 *
 * TODO-6 (gpio.c L94) — Gpio_ReadPinValue() return type was uint8_t but
 *        returned -1 on error.  -1 wraps to 0xFF, which is indistinguishable
 *        from a valid bit value by callers.  Gpio_ReadIP() then computed a
 *        corrupt Nest ID silently.
 *        FIX: return type changed to int.  Negative return = error.
 *
 * TODO-7 (gpio.c L22,27,38) — gpioInit() stored the return values of
 *        register_output_magna() and register_input() in local variables but
 *        never checked them.  A failed registration left i32_value_fd as 0
 *        (stdin) or uninitialised; all subsequent reads/writes operated on
 *        the wrong file descriptor.
 *        FIX: each return is checked; failures are logged; gpioInit() now
 *        returns the count of failed pin registrations (0 = all OK).
 *
 * TODO-8 (gpio.c L117-120) — Gpio_ReadIP() did not validate individual pin
 *        reads.  On any failure (which returned 0xFF per BUG-6) the corrupted
 *        byte was silently multiplied into the Nest ID.
 *        FIX: each read result is validated in gpio_read_nest_id(); the
 *        function aborts and returns -1 if any pin read fails.
 *
 * TODO-9 — No dedicated, clean function existed for reading the Nest ID.
 *        The logic was buried in Gpio_ReadIP() with dead sprintf, commented-
 *        out prints, and no return value or error signalling.
 *        FIX: gpio_read_nest_id() is a self-contained function that returns
 *        the Nest ID (0–15) or -1 on failure, and updates u8_NestId and
 *        Nest_ipaddress[].  Gpio_ReadIP() is kept as a thin wrapper for
 *        backward compatibility.
 * ============================================================================
 */

#ifndef HWD_GPIO_GPIO_H_
#define HWD_GPIO_GPIO_H_

#include <stdint.h>
#include <unistd.h>
#include "gpio_pincfg.h"

/* ============================================================================
 * Chip sysfs path constants
 * ============================================================================
 * Each constant is the path to the sysfs directory for one AXI GPIO IP block.
 * The hex address matches the AXI base address in the Vivado block design /
 * device-tree.  Change only here if the hardware address map changes.
 *
 * NOTE: The #if 0 block (legacy 0x80xxxxxx addresses) is retained as a
 * comment so the old mapping is not lost, but it must NOT be compiled.
 */

/* Legacy hardware revision addresses — do not enable */
#if 0
#define IRQ_CHIP    "/sys/devices/platform/amba_pl@0/80000000.gpio/gpio"
#define OUT_CHIP    "/sys/devices/platform/amba_pl@0/80020000.gpio/gpio"
#define INPUT_CHIP  "/sys/devices/platform/amba_pl@0/80030000.gpio/gpio"
#define DESEZ_CHIP  "/sys/devices/platform/amba_pl@0/80010000.gpio/gpio"
#endif

/* Current hardware revision addresses */
#define IRQ_CHIP    "/sys/devices/platform/amba_pl@0/a01b0000.gpio/gpio"
#define OUT_CHIP    "/sys/devices/platform/amba_pl@0/a01d0000.gpio/gpio"
#define INPUT_CHIP  "/sys/devices/platform/amba_pl@0/a01a0000.gpio/gpio"
#define DESEZ_CHIP  "/sys/devices/platform/amba_pl@0/a01c0000.gpio/gpio"

/* ============================================================================
 * Pin count constants
 * ============================================================================
 * Must match the array sizes declared in gpio.c.
 * Changing these without updating the arrays will cause buffer overflows.
 */
#define GPIO_OUT_PINS       17u   /**< Output pins driven by OUT_CHIP.       */
#define GPIO_DESERZLR_PINS   8u   /**< Deserializer output pins (DESEZ_CHIP).*/
#define GPIO_IRQ_PINS        6u   /**< Interrupt/IRQ input pins (IRQ_CHIP).  */
#define GPIO_INPUT_PINS      4u   /**< General-purpose input pins (INPUT_CHIP).*/

/**
 * Number of GPIO pins used to encode the Nest ID.
 * Must equal GPIO_INPUT_PINS for the current hardware revision.
 * Defined separately so gpio_read_nest_id() is not silently broken if
 * GPIO_INPUT_PINS is ever extended for other purposes.
 */
#define GPIO_NEST_ID_PIN_COUNT  4u

/* ============================================================================
 * Nest ID constants
 * ============================================================================
 * The board Nest ID is a 4-bit integer encoded on INPUT_CHIP pins 0–3.
 * Pin 0 = LSB, Pin 3 = MSB.
 *
 * Bit weight constants for reconstructing the integer from individual bits:
 */
#define TWO_POWER_ZERO   1u  /**< Weight of pin 0 (LSB). */
#define TWO_POWER_ONE    2u  /**< Weight of pin 1.        */
#define TWO_POWER_TWO    4u  /**< Weight of pin 2.        */
#define TWO_POWER_THREE  8u  /**< Weight of pin 3 (MSB).  */

/**
 * Mask applied after summing bits to discard any spurious upper bits.
 * A 4-pin nest ID can only be 0x0–0xF.
 */
#define GPIO_EXTRACT_LAST_NIBBLE  0x0Fu

/**
 * Byte index of the last (4th) octet in the Nest_ipaddress[] string.
 * e.g. "10.0.0.X" — the 'X' starts at index 7.
 */
#define GPIO_LAST_OCTET  7u

/* ============================================================================
 * Return codes
 * ============================================================================
 */
#define GPIO_OK        0    /**< Operation completed successfully.       */
#define GPIO_ERR_FD   -1   /**< I/O error on the sysfs file descriptor. */
#define GPIO_ERR_ARG  -2   /**< Invalid argument (bad index, NULL ptr).  */
#define GPIO_ERR_CHIP -3   /**< Unrecognised chip path string.           */

/* ============================================================================
 * Pin position enumeration
 * ============================================================================
 * Use these symbolic names for all pin-index arguments.
 * Do NOT pass raw integers — the enumeration documents intent and catches
 * out-of-range indices at compile time when used with -Wswitch.
 */
typedef enum e_Gpio_PinPosition
{
    e_Gpio_Posn_0  = 0,
    e_Gpio_Posn_1,
    e_Gpio_Posn_2,
    e_Gpio_Posn_3,
    e_Gpio_Posn_4,
    e_Gpio_Posn_5,
    e_Gpio_Posn_6,
    e_Gpio_Posn_7,
    e_Gpio_Posn_8,
    e_Gpio_Posn_9,
    e_Gpio_Posn_10,
    e_Gpio_Posn_11,
    e_Gpio_Posn_12,
    e_Gpio_Posn_13,
    e_Gpio_Posn_14,
    e_Gpio_Posn_15,
    e_Gpio_Posn_16,
    e_Gpio_Posn_MAX
} Gpio_PinPosition;

/* ============================================================================
 * Public API
 * ============================================================================ */

/**
 * @brief  Initialise all GPIO controllers and open sysfs file descriptors.
 *
 * Registers every output pin on OUT_CHIP and DESEZ_CHIP, and every input pin
 * on INPUT_CHIP.  Must be called exactly once at startup, before any other
 * GPIO function.
 *
 * The IRQ chip is conditionally compiled out (matching the original #if 0
 * block) pending integration with the Xylon driver.
 *
 * @return  Number of pins that failed to register.
 *          0 means all pins are ready.  Any non-zero value means at least
 *          one fd is invalid; the application should treat this as a fatal
 *          initialisation error (BUG-7 fix).
 */
int gpioInit(void);

/**
 * @brief  Drive an output GPIO pin high or low.
 *
 * Selects the correct fd array by comparing @p chip against OUT_CHIP and
 * DESEZ_CHIP (BUG-3 fix).  Writes "1\n" or "0\n" — the correct sysfs
 * format (BUG-2 fix).
 *
 * @param chip         Chip path constant: OUT_CHIP or DESEZ_CHIP.
 * @param u8_PinStatus Drive level — 1 = assert high, 0 = assert low.
 * @param u8_PinIndex  Zero-based pin index within the chip.
 * @return  GPIO_OK on success; GPIO_ERR_ARG, GPIO_ERR_CHIP, or
 *          GPIO_ERR_FD on failure.
 */
int Gpio_SetPinValue(const char *chip, uint8_t u8_PinStatus,
                     uint8_t u8_PinIndex);

/**
 * @brief  Read the current state of a GPIO pin.
 *
 * Uses pread(fd, buf, 2, 0) to always read from byte offset 0 of the sysfs
 * "value" file, making repeated reads on the same open fd reliable (BUG-1
 * fix).  Selects the correct fd array by chip path string comparison, not
 * by hardcoded kernel base numbers (BUG-4 fix).
 *
 * @param chip        Chip path constant: OUT_CHIP, INPUT_CHIP, or DESEZ_CHIP.
 * @param u8_PinIndex Zero-based pin index within the chip.
 * @return  0 or 1 — the current pin state.
 *          GPIO_ERR_FD, GPIO_ERR_ARG, or GPIO_ERR_CHIP on failure.
 *          The return type is int so errors (negative) are always
 *          distinguishable from valid bit values (BUG-6 fix).
 */
int Gpio_ReadPinValue(const char *chip, uint8_t u8_PinIndex);

/**
 * @brief  Read the 4-bit board Nest ID from INPUT_CHIP pins 0–3.
 *
 * Reads each pin with Gpio_ReadPinValue(), converts the sysfs ASCII byte to
 * binary with (val - '0') before arithmetic (BUG-5 fix), validates every
 * read (BUG-8 fix), and writes the result to the global u8_NestId and the
 * last octet of Nest_ipaddress[].
 *
 * This is the preferred function for all new code that needs the Nest ID
 * (BUG-9 fix).
 *
 * @return  Nest ID in the range 0–15 (0x0–0xF) on success.
 *          -1 if any GPIO read fails — callers must check this.
 */
int gpio_read_nest_id(void);

/**
 * @brief  Legacy wrapper — reads the Nest ID and discards the return value.
 *
 * Kept for backward compatibility with callers that used the original
 * Gpio_ReadIP().  For all new code use gpio_read_nest_id() directly so
 * that read failures can be detected.
 */
void Gpio_ReadIP(void);

/* ============================================================================
 * BSP registration functions
 * (implemented in gpio_pincfg.c)
 * ============================================================================ */

/**
 * @brief  Export a GPIO pin and configure it as an output via sysfs.
 *
 * @param pin        Global GPIO number (chip_base + pin_offset).
 * @param direction  Direction string, must be "out".
 * @param gpio_cfg   Pointer to a GpioInitstruct to be populated with the
 *                   opened file descriptor and sysfs path.
 * @return  0 on success; non-zero on failure.
 */
int register_output_magna(unsigned int pin, const char *direction,
                          GpioInitstruct *gpio_cfg);

/**
 * @brief  Export a GPIO pin and configure it as an input via sysfs.
 *
 * @param pin        Global GPIO number.
 * @param direction  Direction string, must be "in".
 * @param gpio_cfg   Pointer to a GpioInitstruct to be populated.
 * @return  0 on success; non-zero on failure.
 */
int register_input(unsigned int pin, const char *direction,
                   GpioInitstruct *gpio_cfg);

/**
 * @brief  Return the kernel GPIO base number for the controller at @p path.
 *
 * Reads the "base" sysfs file inside the chip directory.  The base number
 * is added to a pin's offset to form the global GPIO number passed to
 * register_output_magna() and register_input().
 *
 * @param path  Chip sysfs path constant, e.g. OUT_CHIP.
 * @return  Base number (>= 0) on success; -1 on failure.
 */
int get_gpio_chip_number(const char *path);

#endif /* HWD_GPIO_GPIO_H_ */
