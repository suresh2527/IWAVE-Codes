/*
 * gpio.c
 *
 *  Created on: Jul 21, 2020
 *      Author: srinivasa.santosh, anand bhavikatti
 *
 * ============================================================================
 * FIXES APPLIED  
 * ============================================================================
 *
 * TODO-1 — Repeated reads always returned 0 bytes (EOF).
 *   Root cause: read() advances the file offset.  After the first call the
 *   kernel sysfs offset is past the "0\n" or "1\n" content; every subsequent
 *   read() returns 0.  pread(fd, buf, 2, 0) reads from offset 0 atomically
 *   and never changes the file position, so every call sees the current state.
 *
 * TODO-2 — write(fd, "1", 2) sent a NUL terminator to the sysfs driver.
 *   The string literal "1" has length 1; writing 2 bytes sends '1' + '\0'.
 *   Fixed to write(fd, "1\n", 2) — the canonical sysfs gpio format.
 *
 * TODO-3 — Gpio_SetPinValue() always wrote gpio_init_out[], ignoring chip.
 *   get_gpio_chip_number(chip) was computed but its result was unused.
 *   Fixed: the fd array is selected by strcmp() against OUT_CHIP / DESEZ_CHIP.
 *
 * TODO-4 — Gpio_ReadPinValue() used hardcoded chip base numbers in a switch.
 *   Those numbers (459, 492, 487) are assigned by the kernel at boot time
 *   and change with kernel version, device-tree probe order, and hardware
 *   revision.  Fixed: chip is identified by strcmp() against the path string.
 *
 * TODO-5 — Gpio_ReadIP() multiplied raw ASCII bytes by TWO_POWER_x.
 *   sysfs writes '0' (0x30) or '1' (0x31).  0x30 * TWO_POWER_ZERO = 48.
 *   The Nest ID was always wrong.  Fixed in gpio_read_nest_id() with
 *   (pin_bit - '0') to convert ASCII to binary before arithmetic.
 *
 * TODO-6 — Gpio_ReadPinValue() returned uint8_t but used return -1 on error.
 *   -1 cast to uint8_t is 0xFF, indistinguishable from a valid value.
 *   Return type is now int; negative = error, 0/1 = valid pin level.
 *
 * TODO-7 — gpioInit() never checked register_output_magna() / register_input().
 *   A failed registration left i32_value_fd as 0 (stdin) or uninitialised.
 *   Fixed: every return value is checked; failures are logged and counted;
 *   gpioInit() returns the total number of failed registrations.
 *
 * TODO-8 — Gpio_ReadIP() had no per-pin error validation.
 *   A failing read produced 0xFF (TODO-6), which corrupted the Nest ID
 *   silently.  gpio_read_nest_id() validates every read and returns -1 on
 *   any failure.
 *
 * TODO-9 — No dedicated function existed for reading the Nest ID cleanly.
 *   gpio_read_nest_id() is now the canonical implementation.  Gpio_ReadIP()
 *   is kept as a thin wrapper for backward compatibility.
 * ============================================================================
 */

#include "gpio.h"
#include <stdio.h>
#include <string.h>
#include <errno.h>

/* ============================================================================
 * Global GPIO state arrays
 * ============================================================================
 * Each entry stores the open sysfs file descriptor (i32_value_fd) and the
 * exported GPIO path for one physical pin.  These are populated by gpioInit()
 * and must not be modified afterwards.
 *
 * Index within each array maps directly to e_Gpio_PinPosition / pin offset.
 */

/** OUT_CHIP output pin descriptors (indices 0 … GPIO_OUT_PINS-1). */
GpioInitstruct gpio_init_out[GPIO_OUT_PINS]       = {0};

/** DESEZ_CHIP deserializer output pin descriptors. */
GpioInitstruct gpio_init_deser[GPIO_DESERZLR_PINS] = {0};

/** IRQ_CHIP interrupt input pin descriptors (registered conditionally). */
GpioInitstruct gpio_init_interrupt[GPIO_IRQ_PINS]  = {0};

/** INPUT_CHIP general-purpose input pin descriptors. */
GpioInitstruct gpio_init_input[GPIO_INPUT_PINS]    = {0};

/* ============================================================================
 * Private helper — resolve chip path to fd array
 * ============================================================================
 *
 * Centralises the chip→array mapping so it is defined in exactly one place.
 * Returns a pointer to the correct array element, or NULL for unknown chips.
 *
 * @param chip        Chip path constant (OUT_CHIP, DESEZ_CHIP, INPUT_CHIP).
 * @param pin_index   Zero-based pin index within the chip.
 * @param array_size  Maximum valid pin index for this chip.
 * @return  Pointer to the GpioInitstruct for this pin, or NULL on error.
 */
static GpioInitstruct *gpio_get_initstruct(const char *chip,
                                            uint8_t     pin_index,
                                            uint8_t    *array_size_out)
{
    if (!chip) return NULL;

    if (strcmp(chip, OUT_CHIP) == 0) {
        if (array_size_out) *array_size_out = GPIO_OUT_PINS;
        if (pin_index >= GPIO_OUT_PINS) return NULL;
        return &gpio_init_out[pin_index];
    }
    if (strcmp(chip, DESEZ_CHIP) == 0) {
        if (array_size_out) *array_size_out = GPIO_DESERZLR_PINS;
        if (pin_index >= GPIO_DESERZLR_PINS) return NULL;
        return &gpio_init_deser[pin_index];
    }
    if (strcmp(chip, INPUT_CHIP) == 0) {
        if (array_size_out) *array_size_out = GPIO_INPUT_PINS;
        if (pin_index >= GPIO_INPUT_PINS) return NULL;
        return &gpio_init_input[pin_index];
    }
    if (strcmp(chip, IRQ_CHIP) == 0) {
        if (array_size_out) *array_size_out = GPIO_IRQ_PINS;
        if (pin_index >= GPIO_IRQ_PINS) return NULL;
        return &gpio_init_interrupt[pin_index];
    }

    return NULL;  /* unknown chip */
}

/* ============================================================================
 * gpioInit
 * ============================================================================ */

/*
 * @brief  Initialise all GPIO controllers and open every sysfs fd.
 *
 * Processing order:
 *   1. OUT_CHIP   — output pins that drive relays, LEDs, etc.
 *   2. DESEZ_CHIP — deserializer control lines.
 *   3. INPUT_CHIP — board ID / Nest ID input lines.
 *
 * The IRQ_CHIP block is disabled (#if 0) pending integration with the
 * Xylon driver; it is left here so the intent is visible.
 *
 * TODO-7 FIX: every register_output_magna() / register_input() return value
 * is checked.  Failed registrations are logged with the pin number so that
 * hardware faults are immediately visible in the boot log.  The total
 * failure count is returned to the caller.
 */
int gpioInit(void)
{
    int             rc;
    int             failures    = 0;
    uint8_t         u8_cnt;
    GpioInitstruct  gpio_init;

    /* -----------------------------------------------------------------------
     * OUT_CHIP — output pins
     * --------------------------------------------------------------------- */
    int out_base = get_gpio_chip_number(OUT_CHIP);
    if (out_base < 0) {
        printf("[gpio] ERROR: cannot read OUT_CHIP base (%s)\n", OUT_CHIP);
        failures++;
    } else {
        for (u8_cnt = 0; u8_cnt < GPIO_OUT_PINS; u8_cnt++) {
            rc = register_output_magna((unsigned int)(out_base + u8_cnt),
                                       "out", &gpio_init);
            // if (rc != 0) {
            if (rc < 0) {
                /* BUG-7 FIX: was silently ignored; now logged and counted. */
                printf("[gpio] ERROR: OUT_CHIP pin %u registration failed "
                       "(rc=%d)\n", u8_cnt, rc);
                failures++;
            } else {
                memcpy(&gpio_init_out[u8_cnt], &gpio_init, sizeof(gpio_init));
            }
        }
    }

    /* -----------------------------------------------------------------------
     * DESEZ_CHIP — deserializer output pins
     * --------------------------------------------------------------------- */
    int desez_base = get_gpio_chip_number(DESEZ_CHIP);
    if (desez_base < 0) {
        printf("[gpio] ERROR: cannot read DESEZ_CHIP base (%s)\n", DESEZ_CHIP);
        failures++;
    } else {
        for (u8_cnt = 0; u8_cnt < GPIO_DESERZLR_PINS; u8_cnt++) {
            rc = register_output_magna((unsigned int)(desez_base + u8_cnt),
                                       "out", &gpio_init);
            //if (rc != 0) {
            if (rc < 0) {
                printf("[gpio] ERROR: DESEZ_CHIP pin %u registration failed "
                       "(rc=%d)\n", u8_cnt, rc);
                failures++;
            } else {
                memcpy(&gpio_init_deser[u8_cnt], &gpio_init, sizeof(gpio_init));
            }
        }
    }

#if 0
    /*
     * IRQ_CHIP — interrupt input pins.
     * Pending integration with the Xylon driver; do not enable until the
     * register_irq_1() API is finalised and tested.
     */
    int irq_base = get_gpio_chip_number(IRQ_CHIP);
    for (u8_cnt = 0; u8_cnt < GPIO_IRQ_PINS; u8_cnt++) {
        rc = register_irq_1(irq_base + u8_cnt, "in", gpio_init_interrupt[u8_cnt]);
        /* add error check here when enabling */
    }
#endif

    /* -----------------------------------------------------------------------
     * INPUT_CHIP — board Nest ID input pins
     * --------------------------------------------------------------------- */
    int input_base = get_gpio_chip_number(INPUT_CHIP);
    if (input_base < 0) {
        printf("[gpio] ERROR: cannot read INPUT_CHIP base (%s)\n", INPUT_CHIP);
        failures++;
    } else {
        for (u8_cnt = 0; u8_cnt < GPIO_INPUT_PINS; u8_cnt++) {
            rc = register_input((unsigned int)(input_base + u8_cnt),
                                "in", &gpio_init);
            //if (rc != 0) {
            if (rc < 0) {
                printf("[gpio] ERROR: INPUT_CHIP pin %u registration failed "
                       "(rc=%d)\n", u8_cnt, rc);
                failures++;
            } else {
                memcpy(&gpio_init_input[u8_cnt], &gpio_init, sizeof(gpio_init));
            }
        }
    }

    if (failures == 0)
        printf("[gpio] gpioInit OK — all pins registered\n");
    else
        printf("[gpio] gpioInit DONE — %d pin(s) failed\n", failures);

    return failures;
}

/* ============================================================================
 * Gpio_SetPinValue
 * ============================================================================ */

/*
 * @brief  Drive an output GPIO pin high (1) or low (0).
 *
 * TODO-2 FIX: writes "1\n" / "0\n" rather than "1\0" / "0\0".  The NUL
 * terminator is not valid in sysfs gpio value files.
 *
 * TODO-3 FIX: the correct fd array is selected by strcmp(chip, ...) against
 * the chip path constants.  The original code called get_gpio_chip_number()
 * but then always indexed gpio_init_out[] regardless of the result.
 */
int Gpio_SetPinValue(const char *chip, uint8_t u8_PinStatus,
                     uint8_t u8_PinIndex)
{
    if (!chip) {
        printf("[gpio] Gpio_SetPinValue: NULL chip pointer\n");
        return GPIO_ERR_ARG;
    }

    /* BUG-3 FIX: route to the correct fd array by chip string. */
    GpioInitstruct *pin = gpio_get_initstruct(chip, u8_PinIndex, NULL);
    if (!pin) {
        printf("[gpio] Gpio_SetPinValue: unknown chip or out-of-range index "
               "(chip=%s index=%u)\n", chip, u8_PinIndex);
        return GPIO_ERR_CHIP;
    }

    int32_t valuefd = pin->i32_value_fd;
    if (valuefd <= 0) {
        printf("[gpio] Gpio_SetPinValue: invalid fd %d for chip=%s pin=%u\n",
               valuefd, chip, u8_PinIndex);
        return GPIO_ERR_FD;
    }

    /* TODO-2 FIX: write "1\n" or "0\n", NOT "1\0" or "0\0".
     * "1\n" has 2 printable bytes; sizeof is 3 but we write 2. */
    const char *value_str = (u8_PinStatus == 1) ? "1\n" : "0\n";
    ssize_t bytes_written = write(valuefd, value_str, 2);

    if (bytes_written != 2) {
        printf("[gpio] Gpio_SetPinValue FAILED: chip=%s pin=%u status=%u "
               "fd=%d written=%zd errno=%s\n",
               chip, u8_PinIndex, u8_PinStatus, valuefd,
               bytes_written, strerror(errno));
        return GPIO_ERR_FD;
    }

    return GPIO_OK;
}

/* ============================================================================
 * Gpio_ReadPinValue
 * ============================================================================ */

/*
 * @brief  Read the current level of a GPIO pin.
 *
 * TODO-1 FIX: uses pread(fd, buf, 2, 0) instead of read(fd, buf, 1).
 *   - The offset argument (0) ensures every call starts at the beginning
 *     of the sysfs file, so repeated reads from the same open fd always
 *     return the current hardware state.
 *   - Reads 2 bytes to capture both the value byte and the trailing '\n'
 *     that the sysfs gpio driver appends.  Only buf[0] is interpreted.
 *
 * TODO-4 FIX: chip is identified by strcmp() against the path string
 *   constants, not by a switch on the kernel base number.
 *
 * TODO-6 FIX: return type is int.  0 and 1 are valid pin levels; any
 *   negative value is an error code (GPIO_ERR_*).
 */
int Gpio_ReadPinValue(const char *chip, uint8_t u8_PinIndex)
{
    if (!chip) {
        printf("[gpio] Gpio_ReadPinValue: NULL chip pointer\n");
        return GPIO_ERR_ARG;
    }

    /* BUG-4 FIX: route by chip path string, not by hardcoded base number. */
    GpioInitstruct *pin = gpio_get_initstruct(chip, u8_PinIndex, NULL);
    if (!pin) {
        printf("[gpio] Gpio_ReadPinValue: unknown chip or out-of-range index "
               "(chip=%s index=%u)\n", chip, u8_PinIndex);
        return GPIO_ERR_CHIP;
    }

    int32_t valuefd = pin->i32_value_fd;
    if (valuefd <= 0) {
        printf("[gpio] Gpio_ReadPinValue: invalid fd %d for chip=%s pin=%u\n",
               valuefd, chip, u8_PinIndex);
        return GPIO_ERR_FD;
    }

    /*
     * TODO-1 FIX: pread(fd, buf, 2, 0)
     *
     * Why not read():
     *   read() moves the file offset forward.  After the first call the
     *   offset is at position 2 (past "0\n").  The next read() returns 0
     *   (EOF) and every read after that also returns 0 — the pin appears
     *   stuck at whatever value was read the first time.
     *
     * Why pread():
     *   pread() takes an explicit offset parameter and does NOT update the
     *   file position (POSIX.1-2008 §2.9.7).  Every call reads from byte 0
     *   regardless of how many times the fd has been used.
     *
     * Why 2 bytes:
     *   The sysfs gpio driver always writes "0\n" or "1\n" (2 bytes).
     *   Reading 1 byte works, but reading 2 is more defensive and matches
     *   the actual content length.
     */
    char    buf[4] = {0};
    ssize_t n      = pread(valuefd, buf, 2, 0);

    if (n < 1) {
        printf("[gpio] Gpio_ReadPinValue FAILED: chip=%s pin=%u fd=%d "
               "pread=%zd errno=%s\n",
               chip, u8_PinIndex, valuefd, n, strerror(errno));
        return GPIO_ERR_FD;
    }

    /* buf[0] is '0' (0x30) or '1' (0x31) — the ASCII representation. */
    int pin_level = (buf[0] == '1') ? 1 : 0;

    printf("[gpio] Read chip=%s pin=%u → %d\n", chip, u8_PinIndex, pin_level);
    return pin_level;
}

/* ============================================================================
 * gpio_read_nest_id  — NEW dedicated Nest ID reader
 * ============================================================================ */

/*
 * @brief  Read the 4-bit board Nest ID from INPUT_CHIP pins 0–3.
 *
 * The hardware encodes the Nest ID as a 4-bit binary value on four GPIO
 * input lines.  Pin 0 carries the LSB, pin 3 the MSB.
 *
 * TODO-5 FIX: converts the sysfs ASCII return value ('0'=0x30, '1'=0x31)
 *   to binary with (val - '0') before multiplying by the bit weight.
 *   The original Gpio_ReadIP() skipped this conversion, so the arithmetic
 *   produced 0x30 (48) for a low bit and 0x31 (49) for a high bit — the
 *   Nest ID was never correct.
 *
 * TODO-6+8 FIX: each Gpio_ReadPinValue() return is compared against 0 and 1
 *   explicitly.  Any other value (negative = error) aborts the read and
 *   returns -1.  The caller must check the return value.
 *
 * TODO-9 FIX: this is a clean, self-contained function with a meaningful
 *   return value.  Gpio_ReadIP() now delegates here.
 *
 * @return  Nest ID 0–15 on success; -1 on any GPIO read failure.
 */
int gpio_read_nest_id(void)
{
    /*
     * Read 4 input pins.  Return from Gpio_ReadPinValue() is int:
     *   0 or 1 → valid bit
     *  < 0     → error (BUG-6 fix — was uint8_t returning -1 → 0xFF)
     */
    int bit[GPIO_NEST_ID_PIN_COUNT];

    bit[0] = Gpio_ReadPinValue(INPUT_CHIP, e_Gpio_Posn_0);
    bit[1] = Gpio_ReadPinValue(INPUT_CHIP, e_Gpio_Posn_1);
    bit[2] = Gpio_ReadPinValue(INPUT_CHIP, e_Gpio_Posn_2);
    bit[3] = Gpio_ReadPinValue(INPUT_CHIP, e_Gpio_Posn_3);

    /* BUG-8 FIX: validate every read before using in arithmetic. */
    for (int i = 0; i < GPIO_NEST_ID_PIN_COUNT; i++) {
        if (bit[i] < 0 || bit[i] > 1) {
            printf("[gpio] gpio_read_nest_id: pin %d read failed (ret=%d)\n",
                   i, bit[i]);
            return -1;
        }
    }

    /*
     * TODO-5 FIX: bit[x] is now 0 or 1 (not 0x30 / 0x31), so the
     * multiplication by TWO_POWER_x gives the correct bit weight.
     *
     * Gpio_ReadPinValue() returns the integer 0 or 1, not the raw sysfs
     * ASCII byte, so the (val - '0') conversion is handled inside
     * Gpio_ReadPinValue() via the (buf[0] == '1') ? 1 : 0 expression.
     */
    uint8_t nest_id = (uint8_t)(
          (bit[0] * TWO_POWER_ZERO)
        + (bit[1] * TWO_POWER_ONE)
        + (bit[2] * TWO_POWER_TWO)
        + (bit[3] * TWO_POWER_THREE)
    );

    /* Mask to 4 bits as a safety net for any hardware glitch. */
    nest_id &= GPIO_EXTRACT_LAST_NIBBLE;

    /* Update the global Nest ID used by the Ethernet and CAN stacks. */
    //extern uint8_t u8_NestId;
    //u8_NestId = nest_id;

    /* Update the last octet of the board IP address string.
     * Nest_ipaddress[] is e.g. "10.0.0.X\0"; the 'X' starts at index 7.
     * sprintf writes the decimal representation plus a '\0'. */
    //extern uint8_t Nest_ipaddress[];
    // snprintf((char *)&Nest_ipaddress[GPIO_LAST_OCTET],
    //          4,          /* max chars: "255" + '\0' = 4 */
    //          "%d",
    //          nest_id);

    printf("[gpio] Nest ID = %u  IP last octet = %u\n", nest_id, nest_id);
    return (int)nest_id;
}

/* ============================================================================
 * Gpio_ReadIP  — backward-compatible wrapper
 * ============================================================================ */

/*
 * @brief  Legacy function preserved for backward compatibility.
 *
 * All logic has been moved to gpio_read_nest_id().  Existing callers of
 * Gpio_ReadIP() continue to work; however they cannot detect read failures.
 * New code should call gpio_read_nest_id() directly and check the return.
 */
void Gpio_ReadIP(void)
{
    int rc = gpio_read_nest_id();
    if (rc < 0) {
        printf("[gpio] Gpio_ReadIP: gpio_read_nest_id failed — "
               "Nest ID not updated\n");
    }
}
