/*
 * ICM40609D_it.h
 *
 *  Created on: Dec 24, 2026
 *      Author: ZARO
 */

#ifndef ICM40609D_IT_H
#define ICM40609D_IT_H

#include "stm32h7xx_hal.h"
#include <stdint.h>

// Πρώτο byte SPI: bit 7 = 1 για ανάγνωση, 0 για εγγραφή, bits 6:0 = διεύθυνση καταχωρητή
#define ICM40609D_SPI_READ_BIT            (0x80U)

// Επιλογή register bank (ο REG_BANK_SEL είναι προσβάσιμος από όλα τα banks)
#define ICM40609D_REG_BANK_SEL            (0x76U)
#define ICM40609D_BANK_0                  (0x00U)   // Default μετά από reset
#define ICM40609D_BANK_1                  (0x01U)     // Φίλτρα gyro, timestamp, SPI 3/4-wire
#define ICM40609D_BANK_2                  (0x02U)     // Φίλτρο anti-alias του accel
#define ICM40609D_BANK_4                  (0x04U)   // Offsets χρήστη

// ---------------- BANK 0: ταυτότητα, reset, κατάσταση ----------------
#define ICM40609D_REG_DEVICE_CONFIG       (0x11U)   // Soft reset και SPI mode
#define ICM40609D_REG_INT_STATUS          (0x2DU)   // Σημαίες reset done / data ready (μηδενίζονται με την ανάγνωση)
#define ICM40609D_REG_WHO_AM_I            (0x75U)   // Ταυτότητα αισθητήρα

// ---------------- BANK 0: μετρήσεις (MSB πρώτα με τις default ρυθμίσεις) ----------------
#define ICM40609D_REG_TEMP_DATA1          (0x1DU)   // Θερμοκρασία [15:8], αρχή του burst read
#define ICM40609D_REG_TEMP_DATA0          (0x1EU)   // Θερμοκρασία [7:0]
#define ICM40609D_REG_ACCEL_DATA_X1       (0x1FU)   // Επιτάχυνση X [15:8]
#define ICM40609D_REG_ACCEL_DATA_X0       (0x20U)   // Επιτάχυνση X [7:0]
#define ICM40609D_REG_ACCEL_DATA_Y1       (0x21U)   // Επιτάχυνση Y [15:8]
#define ICM40609D_REG_ACCEL_DATA_Y0       (0x22U)   // Επιτάχυνση Y [7:0]
#define ICM40609D_REG_ACCEL_DATA_Z1       (0x23U)   // Επιτάχυνση Z [15:8]
#define ICM40609D_REG_ACCEL_DATA_Z0       (0x24U)   // Επιτάχυνση Z [7:0]
#define ICM40609D_REG_GYRO_DATA_X1        (0x25U)   // Γωνιακή ταχύτητα X [15:8]
#define ICM40609D_REG_GYRO_DATA_X0        (0x26U)   // Γωνιακή ταχύτητα X [7:0]
#define ICM40609D_REG_GYRO_DATA_Y1        (0x27U)   // Γωνιακή ταχύτητα Y [15:8]
#define ICM40609D_REG_GYRO_DATA_Y0        (0x28U)   // Γωνιακή ταχύτητα Y [7:0]
#define ICM40609D_REG_GYRO_DATA_Z1        (0x29U)   // Γωνιακή ταχύτητα Z [15:8]
#define ICM40609D_REG_GYRO_DATA_Z0        (0x2AU)   // Γωνιακή ταχύτητα Z [7:0], τέλος του burst read

// ---------------- BANK 0: ρυθμίσεις ----------------
#define ICM40609D_REG_INTF_CONFIG0        (0x4CU)   // Endianness δεδομένων, απενεργοποίηση I2C
#define ICM40609D_REG_PWR_MGMT0           (0x4EU)   // Λειτουργία accel / gyro / αισθητήρα θερμοκρασίας
#define ICM40609D_REG_GYRO_CONFIG0        (0x4FU)   // Κλίμακα και ODR του gyro
#define ICM40609D_REG_ACCEL_CONFIG0       (0x50U)   // Κλίμακα και ODR του accel
#define ICM40609D_REG_GYRO_CONFIG1        (0x51U)   // Φίλτρο θερμοκρασίας, τάξη φίλτρου gyro
#define ICM40609D_REG_GYRO_ACCEL_CONFIG0  (0x52U)   // Εύρος ζώνης φίλτρων accel και gyro
#define ICM40609D_REG_ACCEL_CONFIG1       (0x53U)   // Τάξη φίλτρου accel
#define ICM40609D_REG_DRIVE_CONFIG        (0x13U)   // Ταχύτητα ακμών (slew rate) των εξόδων SPI
#define ICM40609D_REG_INTF_CONFIG1        (0x4DU)   // Test mode (bits 7:6 = 01 για κανονική λειτουργία) και πηγή ρολογιού

// ---------------- BANK 4: offsets χρήστη (12-bit ανά άξονα) ----------------
#define ICM40609D_REG_OFFSET_USER0        (0x77U)   // Gyro X [7:0]
#define ICM40609D_REG_OFFSET_USER1        (0x78U)   // Gyro Y [11:8] | Gyro X [11:8]
#define ICM40609D_REG_OFFSET_USER2        (0x79U)   // Gyro Y [7:0]
#define ICM40609D_REG_OFFSET_USER3        (0x7AU)   // Gyro Z [7:0]
#define ICM40609D_REG_OFFSET_USER4        (0x7BU)   // Accel X [11:8] | Gyro Z [11:8]
#define ICM40609D_REG_OFFSET_USER5        (0x7CU)   // Accel X [7:0]
#define ICM40609D_REG_OFFSET_USER6        (0x7DU)   // Accel Y [7:0]
#define ICM40609D_REG_OFFSET_USER7        (0x7EU)   // Accel Z [11:8] | Accel Y [11:8]
#define ICM40609D_REG_OFFSET_USER8        (0x7FU)   // Accel Z [7:0]

// Αναμενόμενες τιμές, εντολές και μήκη
#define ICM40609D_WHO_AM_I_EXPECTED       (0x3BU)
#define ICM40609D_SOFT_RESET_CMD          (0x01U)   // Μετά την εγγραφή απαιτείται αναμονή 1 ms
#define ICM40609D_SENSOR_DATA_LEN         (14U)     // 2 bytes θερμοκρασία + 6 accel + 6 gyro
#define ICM40609D_OFFSET_USER_LEN         (9U)      // OFFSET_USER0 έως OFFSET_USER8

// ================= ΤΙΜΕΣ BITFIELDS (ήδη στη σωστή θέση bit, συνδυάζονται με |) =================

// INT_STATUS
#define ICM40609D_INT_DATA_RDY            (0x08U)   // Bit 3: νέα δεδομένα διαθέσιμα
#define ICM40609D_INT_RESET_DONE          (0x10U)   // Bit 4: ολοκληρώθηκε το soft reset

// Σταθερές τιμές επικοινωνίας που γράφονται στο init
#define ICM40609D_DRIVE_CONFIG_SPI        (0x05U)   // Slew rate < 2 ns για SPI
#define ICM40609D_INTF_CONFIG0_SPI        (0x33U)   // Big-endian δεδομένα, I2C απενεργοποιημένο
#define ICM40609D_INTF_CONFIG1_NORMAL     (0x51U)   // Κανονική λειτουργία, PLL όταν είναι διαθέσιμο

// PWR_MGMT0: gyro στα bits 3:2, accel στα bits 1:0
#define ICM40609D_PWR_ALL_OFF             (0x00U)   // Accel και gyro κλειστά (απαραίτητο πριν από αλλαγή ρυθμίσεων)
#define ICM40609D_PWR_ACCEL_LN            (0x03U)   // Accel σε Low Noise
#define ICM40609D_PWR_GYRO_LN             (0x0CU)   // Gyro σε Low Noise

// GYRO_CONFIG0 bits 7:5: κλίμακα gyro
#define ICM40609D_GYRO_FS_2000DPS         (0x00U)
#define ICM40609D_GYRO_FS_1000DPS         (0x20U)
#define ICM40609D_GYRO_FS_500DPS          (0x40U)
#define ICM40609D_GYRO_FS_250DPS          (0x60U)
#define ICM40609D_GYRO_FS_125DPS          (0x80U)
#define ICM40609D_GYRO_FS_62_5DPS         (0xA0U)
#define ICM40609D_GYRO_FS_31_25DPS        (0xC0U)
#define ICM40609D_GYRO_FS_15_625DPS       (0xE0U)

// ACCEL_CONFIG0 bits 7:5: κλίμακα accel
#define ICM40609D_ACCEL_FS_32G            (0x00U)
#define ICM40609D_ACCEL_FS_16G            (0x20U)
#define ICM40609D_ACCEL_FS_8G             (0x40U)
#define ICM40609D_ACCEL_FS_4G             (0x60U)

// GYRO_CONFIG0 / ACCEL_CONFIG0 bits 3:0: ρυθμός δειγμάτων (ίδιοι κωδικοί για gyro και accel σε Low Noise)
#define ICM40609D_ODR_32KHZ               (0x01U)
#define ICM40609D_ODR_16KHZ               (0x02U)
#define ICM40609D_ODR_8KHZ                (0x03U)
#define ICM40609D_ODR_4KHZ                (0x04U)
#define ICM40609D_ODR_2KHZ                (0x05U)
#define ICM40609D_ODR_1KHZ                (0x06U)
#define ICM40609D_ODR_200HZ               (0x07U)
#define ICM40609D_ODR_100HZ               (0x08U)
#define ICM40609D_ODR_50HZ                (0x09U)
#define ICM40609D_ODR_25HZ                (0x0AU)
#define ICM40609D_ODR_12_5HZ              (0x0BU)
#define ICM40609D_ODR_500HZ               (0x0FU)   // Εκτός σειράς: ο κωδικός είναι 1111

// GYRO_CONFIG1: τάξη φίλτρου gyro (τα reserved bits και το DEC2_M2 κρατούν τη reset τιμή τους)
#define ICM40609D_GYRO_FILT_ORD_1         (0x12U)
#define ICM40609D_GYRO_FILT_ORD_2         (0x16U)
#define ICM40609D_GYRO_FILT_ORD_3         (0x1AU)   // Τιμή μετά από reset

// ACCEL_CONFIG1: τάξη φίλτρου accel (τα reserved bits και το DEC2_M2 κρατούν τη reset τιμή τους)
#define ICM40609D_ACCEL_FILT_ORD_1        (0x05U)
#define ICM40609D_ACCEL_FILT_ORD_2        (0x0DU)
#define ICM40609D_ACCEL_FILT_ORD_3        (0x15U)   // Τιμή μετά από reset

// GYRO_ACCEL_CONFIG0: εύρος ζώνης φίλτρων σε Low Noise, gyro στα bits 3:0 και accel στα bits 7:4
// Η επιλογή ισχύει για ODR έως 1 kHz, σε μεγαλύτερο ODR το εύρος ζώνης είναι σταθερό
#define ICM40609D_ACCEL_FILT_BW_POS       (4U)      // Μετατόπιση του κωδικού για το accel
#define ICM40609D_FILT_BW_ODR_DIV_2       (0x00U)   // ODR / 2
#define ICM40609D_FILT_BW_DIV_4           (0x01U)   // max(400 Hz, ODR) / 4, τιμή μετά από reset
#define ICM40609D_FILT_BW_DIV_5           (0x02U)   // max(400 Hz, ODR) / 5
#define ICM40609D_FILT_BW_DIV_8           (0x03U)   // max(400 Hz, ODR) / 8
#define ICM40609D_FILT_BW_DIV_10          (0x04U)   // max(400 Hz, ODR) / 10
#define ICM40609D_FILT_BW_DIV_16          (0x05U)   // max(400 Hz, ODR) / 16
#define ICM40609D_FILT_BW_DIV_20          (0x06U)   // max(400 Hz, ODR) / 20
#define ICM40609D_FILT_BW_DIV_40          (0x07U)   // max(400 Hz, ODR) / 40

// Χρόνοι αναμονής σε ms (για HAL_Delay)
#define ICM40609D_RESET_DELAY_MS          (1U)      // Μετά το soft reset, πριν από κάθε άλλη πρόσβαση
#define ICM40609D_MODE_DELAY_MS           (1U)      // Μετά την έξοδο από OFF: απαιτούνται 200 us χωρίς εγγραφές
#define ICM40609D_GYRO_START_DELAY_MS     (45U)     // Ελάχιστος χρόνος που μένει ανοιχτό το gyro
#define ICM40609D_POWER_ON_DELAY_MS       (1U)      // Μετά την τροφοδοσία, πριν από την πρώτη πρόσβαση
#define ICM40609D_IT_TIMEOUT_MS           (5U)      // Πάνω από αυτό, μια ανάγνωση με interrupt θεωρείται κολλημένη

// ================= ΣΤΑΘΕΡΕΣ ΜΕΤΑΤΡΟΠΗΣ =================

// Ευαισθησία gyro σε LSB/(deg/s), ανάλογα με την κλίμακα
#define ICM40609D_GYRO_SENS_2000DPS       (16.4f)
#define ICM40609D_GYRO_SENS_1000DPS       (32.8f)
#define ICM40609D_GYRO_SENS_500DPS        (65.5f)
#define ICM40609D_GYRO_SENS_250DPS        (131.0f)
#define ICM40609D_GYRO_SENS_125DPS        (262.0f)
#define ICM40609D_GYRO_SENS_62_5DPS       (524.3f)
#define ICM40609D_GYRO_SENS_31_25DPS      (1048.6f)
#define ICM40609D_GYRO_SENS_15_625DPS     (2097.2f)

// Ευαισθησία accel σε LSB/g, ανάλογα με την κλίμακα
#define ICM40609D_ACCEL_SENS_32G          (1024.0f)
#define ICM40609D_ACCEL_SENS_16G          (2048.0f)
#define ICM40609D_ACCEL_SENS_8G           (4096.0f)
#define ICM40609D_ACCEL_SENS_4G           (8192.0f)

// Θερμοκρασία σε °C = (TEMP_DATA / 132.48) + 25
#define ICM40609D_TEMP_SENS               (132.48f)
#define ICM40609D_TEMP_OFFSET_C           (25.0f)

// Offsets χρήστη: ανάλυση 1/32 deg/s και 0.5 mg, ανεξάρτητα από την κλίμακα
#define ICM40609D_GYRO_OFFSET_LSB_PER_DPS (32.0f)
#define ICM40609D_ACCEL_OFFSET_LSB_PER_G  (2000.0f)
#define ICM40609D_GYRO_OFFSET_MAX_DPS     (64.0f)   // Όριο ±64 deg/s
#define ICM40609D_ACCEL_OFFSET_MAX_G      (1.0f)    // Όριο ±1 g

// Τιμή που δίνει ο αισθητήρας όταν δεν υπάρχει έγκυρο δείγμα
#define ICM40609D_INVALID_SAMPLE          (-32768)

// Calibration του gyro στην εκκίνηση
#define ICM40609D_CAL_SAMPLES             (1000U)   // Πλήθος αναγνώσεων
#define ICM40609D_CAL_MIN_VALID           (100U)    // Ελάχιστα έγκυρα δείγματα για αξιόπιστο μέσο όρο
#define ICM40609D_CAL_SAMPLE_DELAY_MS     (1U)      // Αναμονή ανάμεσα στις αναγνώσεις
#define ICM40609D_CAL_MAX_SPREAD_DPS      (3.0f)    // Μέγιστη διαφορά max - min σε ακινησία, σε deg/s (ΝΑ ΤΟ ΔΟΥΜΕ ΚΑΙ ΑΥΤΟ)
#define ICM40609D_CAL_MAX_OFFSET_DPS      (5.0f)    // Μέγιστο αποδεκτό offset, σε deg/s (ΝΑ ΤΟ ΔΟΥΜΕ ΚΑΙ ΑΥΤΟ)

// ################# ΠΡΟΑΙΡΕΤΙΚΕΣ ΛΕΙΤΟΥΡΓΙΕΣ (δεν τις χρησιμοποιεί η βασική ανάγνωση) #################

// ---------------- BANK 0: υπόλοιποι καταχωρητές ----------------
#define ICM40609D_REG_INT_CONFIG             (0x14U)     // Ηλεκτρική συμπεριφορά των pins INT1 / INT2
#define ICM40609D_REG_FIFO_CONFIG            (0x16U)     // Λειτουργία FIFO
#define ICM40609D_REG_TMST_FSYNCH            (0x2BU)     // Χρόνος από FSYNC [15:8]
#define ICM40609D_REG_TMST_FSYNCL            (0x2CU)     // Χρόνος από FSYNC [7:0]
#define ICM40609D_REG_FIFO_COUNTH            (0x2EU)     // Πλήθος στη FIFO [15:8]
#define ICM40609D_REG_FIFO_COUNTL            (0x2FU)     // Πλήθος στη FIFO [7:0], η ανάγνωσή του ανανεώνει και τα δύο
#define ICM40609D_REG_FIFO_DATA              (0x30U)     // Θύρα ανάγνωσης της FIFO
#define ICM40609D_REG_INT_STATUS2            (0x37U)     // Σημαίες wake-on-motion (μηδενίζονται με την ανάγνωση)
#define ICM40609D_REG_SIGNAL_PATH_RESET      (0x4BU)     // Επανεκκίνηση σήματος, άδειασμα FIFO
#define ICM40609D_REG_TMST_CONFIG            (0x54U)     // Ρυθμίσεις timestamp
#define ICM40609D_REG_WOM_CONFIG             (0x57U)     // Ρυθμίσεις wake-on-motion
#define ICM40609D_REG_FIFO_CONFIG1           (0x5FU)     // Περιεχόμενο της FIFO
#define ICM40609D_REG_FIFO_CONFIG2           (0x60U)     // Όριο FIFO (watermark) [7:0]
#define ICM40609D_REG_FIFO_CONFIG3           (0x61U)     // Όριο FIFO (watermark) [11:8], ποτέ συνολικά 0
#define ICM40609D_REG_FSYNC_CONFIG           (0x62U)     // Ρυθμίσεις FSYNC
#define ICM40609D_REG_INT_CONFIG0            (0x63U)     // Πότε μηδενίζονται τα interrupts σε latched mode
#define ICM40609D_REG_INT_CONFIG1            (0x64U)     // Χρονισμός παλμού των INT1 / INT2
#define ICM40609D_REG_INT_SOURCE0            (0x65U)     // Ποια γεγονότα πάνε στο INT1
#define ICM40609D_REG_INT_SOURCE1            (0x66U)     // Wake-on-motion στο INT1
#define ICM40609D_REG_INT_SOURCE3            (0x68U)     // Ποια γεγονότα πάνε στο INT2
#define ICM40609D_REG_INT_SOURCE4            (0x69U)     // Wake-on-motion στο INT2
#define ICM40609D_REG_FIFO_LOST_PKT0         (0x6CU)     // Χαμένα πακέτα FIFO, πρώτο byte
#define ICM40609D_REG_FIFO_LOST_PKT1         (0x6DU)     // Χαμένα πακέτα FIFO, δεύτερο byte
#define ICM40609D_REG_SELF_TEST_CONFIG       (0x70U)     // Ενεργοποίηση self-test

// ---------------- BANK 1 ----------------
#define ICM40609D_REG_SENSOR_CONFIG0         (0x03U)     // Απενεργοποίηση μεμονωμένων αξόνων
#define ICM40609D_REG_GYRO_CONFIG_STATIC2    (0x0BU)     // Διακόπτες anti-alias και notch του gyro
#define ICM40609D_REG_GYRO_CONFIG_STATIC3    (0x0CU)     // Gyro anti-alias DELT
#define ICM40609D_REG_GYRO_CONFIG_STATIC4    (0x0DU)     // Gyro anti-alias DELTSQR [7:0]
#define ICM40609D_REG_GYRO_CONFIG_STATIC5    (0x0EU)     // Gyro anti-alias BITSHIFT [7:4] | DELTSQR [11:8]
#define ICM40609D_REG_GYRO_CONFIG_STATIC6    (0x0FU)     // Notch gyro X, COSWZ [7:0]
#define ICM40609D_REG_GYRO_CONFIG_STATIC7    (0x10U)     // Notch gyro Y, COSWZ [7:0]
#define ICM40609D_REG_GYRO_CONFIG_STATIC8    (0x11U)     // Notch gyro Z, COSWZ [7:0]
#define ICM40609D_REG_GYRO_CONFIG_STATIC9    (0x12U)     // Notch gyro, COSWZ [8] και COSWZ_SEL
#define ICM40609D_REG_GYRO_CONFIG_STATIC10   (0x13U)     // Εύρος notch gyro
#define ICM40609D_REG_XG_ST_DATA             (0x5FU)     // Εργοστασιακή τιμή self-test gyro X
#define ICM40609D_REG_YG_ST_DATA             (0x60U)     // Εργοστασιακή τιμή self-test gyro Y
#define ICM40609D_REG_ZG_ST_DATA             (0x61U)     // Εργοστασιακή τιμή self-test gyro Z
#define ICM40609D_REG_TMSTVAL0               (0x62U)     // Timestamp [7:0]
#define ICM40609D_REG_TMSTVAL1               (0x63U)     // Timestamp [15:8]
#define ICM40609D_REG_TMSTVAL2               (0x64U)     // Timestamp [19:16]
#define ICM40609D_REG_INTF_CONFIG4           (0x7AU)     // 3-wire ή 4-wire SPI
#define ICM40609D_REG_INTF_CONFIG5           (0x7BU)     // Λειτουργία του pin 19 (INT2 ή FSYNC)

// ---------------- BANK 2 ----------------
#define ICM40609D_REG_ACCEL_CONFIG_STATIC2   (0x03U)     // Accel anti-alias DELT [6:1] και διακόπτης [0]
#define ICM40609D_REG_ACCEL_CONFIG_STATIC3   (0x04U)     // Accel anti-alias DELTSQR [7:0]
#define ICM40609D_REG_ACCEL_CONFIG_STATIC4   (0x05U)     // Accel anti-alias BITSHIFT [7:4] | DELTSQR [11:8]
#define ICM40609D_REG_XA_ST_DATA             (0x3BU)     // Εργοστασιακή τιμή self-test accel X
#define ICM40609D_REG_YA_ST_DATA             (0x3CU)     // Εργοστασιακή τιμή self-test accel Y
#define ICM40609D_REG_ZA_ST_DATA             (0x3DU)     // Εργοστασιακή τιμή self-test accel Z

// ---------------- BANK 4: κατώφλια wake-on-motion ----------------
#define ICM40609D_REG_ACCEL_WOM_X_THR        (0x4AU)     // Κατώφλι accel X
#define ICM40609D_REG_ACCEL_WOM_Y_THR        (0x4BU)     // Κατώφλι accel Y
#define ICM40609D_REG_ACCEL_WOM_Z_THR        (0x4CU)     // Κατώφλι accel Z

// Pins INT1 / INT2 (INT_CONFIG), οι default τιμές είναι παλμός, open drain, active low
#define ICM40609D_INT1_ACTIVE_HIGH           (0x01U)
#define ICM40609D_INT1_PUSH_PULL             (0x02U)
#define ICM40609D_INT1_LATCHED               (0x04U)
#define ICM40609D_INT2_ACTIVE_HIGH           (0x08U)
#define ICM40609D_INT2_PUSH_PULL             (0x10U)
#define ICM40609D_INT2_LATCHED               (0x20U)

// INT_CONFIG0: μηδενισμός interrupt σε latched mode (default: με ανάγνωση του status)
#define ICM40609D_INT_CLEAR_DRDY_ON_FIFO     (0x20U)     // Με ανάγνωση 1 byte από τη FIFO
#define ICM40609D_INT_CLEAR_DRDY_ON_BOTH     (0x30U)     // Με ανάγνωση status και FIFO
#define ICM40609D_INT_CLEAR_THS_ON_FIFO      (0x08U)
#define ICM40609D_INT_CLEAR_THS_ON_BOTH      (0x0CU)
#define ICM40609D_INT_CLEAR_FULL_ON_FIFO     (0x02U)
#define ICM40609D_INT_CLEAR_FULL_ON_BOTH     (0x03U)

// INT_CONFIG1: το bit 4 πρέπει να γίνει 0 για σωστή λειτουργία των INT1 / INT2
#define ICM40609D_INT_CONFIG1_ODR_BELOW_4KHZ (0x00U)     // Παλμός 100 us
#define ICM40609D_INT_CONFIG1_ODR_4KHZ_UP    (0x60U)     // Παλμός 8 us, υποχρεωτικό για ODR >= 4 kHz

// Υπόλοιπα bits του INT_STATUS (ίδιες θέσεις και στους INT_SOURCE0 / INT_SOURCE3)
#define ICM40609D_INT_AGC_RDY                (0x01U)
#define ICM40609D_INT_FIFO_FULL              (0x02U)
#define ICM40609D_INT_FIFO_THS               (0x04U)
#define ICM40609D_INT_PLL_RDY                (0x20U)
#define ICM40609D_INT_FSYNC                  (0x40U)

// Wake-on-motion: INT_STATUS2, INT_SOURCE1 και INT_SOURCE4
#define ICM40609D_INT_WOM_X                  (0x01U)
#define ICM40609D_INT_WOM_Y                  (0x02U)
#define ICM40609D_INT_WOM_Z                  (0x04U)

// WOM_CONFIG
#define ICM40609D_WOM_ENABLE                 (0x01U)     // WOM_MODE1 = 01
#define ICM40609D_WOM_COMPARE_PREVIOUS       (0x04U)     // Σύγκριση με το προηγούμενο δείγμα αντί για το αρχικό
#define ICM40609D_WOM_ALL_AXES               (0x08U)     // Απαιτούνται όλοι οι άξονες (AND) αντί για οποιονδήποτε (OR)
#define ICM40609D_WOM_THR_LSB_PER_G          (256.0f)    // Ανάλυση κατωφλίου 1/256 g, εύρος 0 έως 1 g

// SIGNAL_PATH_RESET
#define ICM40609D_FIFO_FLUSH                 (0x02U)
#define ICM40609D_TMST_STROBE                (0x04U)     // Αποθήκευση του μετρητή στους TMSTVAL0..2
#define ICM40609D_ABORT_AND_RESET            (0x08U)

// DEVICE_CONFIG / DRIVE_CONFIG: εναλλακτικές τιμές
#define ICM40609D_SPI_MODE_1_2               (0x10U)     // SPI modes 1 και 2 αντί για 0 και 3
#define ICM40609D_SPI_SLEW_20_60NS           (0x00U)
#define ICM40609D_SPI_SLEW_12_36NS           (0x01U)
#define ICM40609D_SPI_SLEW_6_18NS            (0x02U)
#define ICM40609D_SPI_SLEW_4_12NS            (0x03U)
#define ICM40609D_SPI_SLEW_2_6NS             (0x04U)

// INTF_CONFIG0 / INTF_CONFIG1: μεμονωμένα bits
#define ICM40609D_SENSOR_DATA_BIG_ENDIAN     (0x10U)
#define ICM40609D_FIFO_COUNT_BIG_ENDIAN      (0x20U)
#define ICM40609D_FIFO_COUNT_RECORDS         (0x40U)     // Μέτρηση σε πακέτα αντί για bytes
#define ICM40609D_HOLD_LAST_DATA             (0x80U)     // Διατήρηση της τελευταίας έγκυρης τιμής αντί για -32768
#define ICM40609D_ACCEL_LP_CLK_RC            (0x08U)     // Ρολόι RC για το accel σε Low Power

// PWR_MGMT0: υπόλοιπες λειτουργίες
#define ICM40609D_PWR_ACCEL_LP               (0x02U)     // Accel σε Low Power
#define ICM40609D_PWR_GYRO_STANDBY           (0x04U)
#define ICM40609D_PWR_IDLE                   (0x10U)     // Ο ταλαντωτής RC μένει ανοιχτός
#define ICM40609D_PWR_TEMP_DIS               (0x20U)     // Κλείσιμο αισθητήρα θερμοκρασίας

// ODR του accel μόνο για Low Power
#define ICM40609D_ACCEL_ODR_6_25HZ           (0x0CU)
#define ICM40609D_ACCEL_ODR_3_125HZ          (0x0DU)
#define ICM40609D_ACCEL_ODR_1_5625HZ         (0x0EU)

// GYRO_ACCEL_CONFIG0: υπόλοιπες επιλογές
#define ICM40609D_FILT_BW_LOW_LATENCY_14     (0x0EU)     // Χαμηλή καθυστέρηση, max(400 Hz, ODR)
#define ICM40609D_FILT_BW_LOW_LATENCY_15     (0x0FU)     // Χαμηλή καθυστέρηση, max(200 Hz, 8*ODR)
#define ICM40609D_ACCEL_LP_AVG_1X            (0x10U)     // Μόνο για accel σε Low Power
#define ICM40609D_ACCEL_LP_AVG_16X           (0x60U)     // Μόνο για accel σε Low Power

// GYRO_CONFIG1 bits 7:5: φίλτρο θερμοκρασίας, συνδυάζεται με το GYRO_FILT_ORD_x
#define ICM40609D_TEMP_BW_4000HZ             (0x00U)
#define ICM40609D_TEMP_BW_170HZ              (0x20U)
#define ICM40609D_TEMP_BW_82HZ               (0x40U)
#define ICM40609D_TEMP_BW_40HZ               (0x60U)
#define ICM40609D_TEMP_BW_20HZ               (0x80U)
#define ICM40609D_TEMP_BW_10HZ               (0xA0U)
#define ICM40609D_TEMP_BW_5HZ                (0xC0U)

// SENSOR_CONFIG0: απενεργοποίηση αξόνων, μαζί με το SENSOR_CONFIG0_BASE
#define ICM40609D_SENSOR_CONFIG0_BASE        (0x40U)     // Reserved bits με τη reset τιμή τους
#define ICM40609D_DISABLE_ACCEL_X            (0x01U)
#define ICM40609D_DISABLE_ACCEL_Y            (0x02U)
#define ICM40609D_DISABLE_ACCEL_Z            (0x04U)
#define ICM40609D_DISABLE_GYRO_X             (0x08U)
#define ICM40609D_DISABLE_GYRO_Y             (0x10U)
#define ICM40609D_DISABLE_GYRO_Z             (0x20U)

// INTF_CONFIG4 / INTF_CONFIG5 (οι reserved θέσεις κρατούν τη reset τιμή τους)
#define ICM40609D_SPI_4WIRE                  (0x02U)
#define ICM40609D_PIN19_INT2                 (0x20U)
#define ICM40609D_PIN19_FSYNC                (0x22U)

// GYRO_CONFIG_STATIC2: φίλτρα gyro (1 = κλειστό)
#define ICM40609D_GYRO_NF_DIS                (0x01U)     // Κλείσιμο notch
#define ICM40609D_GYRO_AAF_DIS               (0x02U)     // Κλείσιμο anti-alias

// ACCEL_CONFIG_STATIC2
#define ICM40609D_ACCEL_AAF_DIS              (0x01U)     // Κλείσιμο anti-alias του accel
#define ICM40609D_ACCEL_AAF_DELT_POS         (1U)        // Το DELT του accel μπαίνει στα bits 6:1, του gyro στα bits 5:0
#define ICM40609D_AAF_BITSHIFT_POS           (4U)        // Το BITSHIFT μπαίνει στα bits 7:4, το DELTSQR [11:8] στα bits 3:0

// Τιμές anti-alias ανά συχνότητα αποκοπής (ίδιες για gyro και accel, πάντα και οι τρεις μαζί)
#define ICM40609D_AAF_42HZ_DELT              (1U)
#define ICM40609D_AAF_42HZ_DELTSQR           (1U)
#define ICM40609D_AAF_42HZ_BITSHIFT          (15U)
#define ICM40609D_AAF_84HZ_DELT              (2U)
#define ICM40609D_AAF_84HZ_DELTSQR           (4U)
#define ICM40609D_AAF_84HZ_BITSHIFT          (13U)
#define ICM40609D_AAF_126HZ_DELT             (3U)
#define ICM40609D_AAF_126HZ_DELTSQR          (9U)
#define ICM40609D_AAF_126HZ_BITSHIFT         (12U)
#define ICM40609D_AAF_170HZ_DELT             (4U)
#define ICM40609D_AAF_170HZ_DELTSQR          (16U)
#define ICM40609D_AAF_170HZ_BITSHIFT         (11U)
#define ICM40609D_AAF_213HZ_DELT             (5U)
#define ICM40609D_AAF_213HZ_DELTSQR          (25U)
#define ICM40609D_AAF_213HZ_BITSHIFT         (10U)
#define ICM40609D_AAF_258HZ_DELT             (6U)
#define ICM40609D_AAF_258HZ_DELTSQR          (36U)
#define ICM40609D_AAF_258HZ_BITSHIFT         (10U)
#define ICM40609D_AAF_303HZ_DELT             (7U)
#define ICM40609D_AAF_303HZ_DELTSQR          (49U)
#define ICM40609D_AAF_303HZ_BITSHIFT         (9U)
#define ICM40609D_AAF_348HZ_DELT             (8U)
#define ICM40609D_AAF_348HZ_DELTSQR          (64U)
#define ICM40609D_AAF_348HZ_BITSHIFT         (9U)
#define ICM40609D_AAF_394HZ_DELT             (9U)
#define ICM40609D_AAF_394HZ_DELTSQR          (81U)
#define ICM40609D_AAF_394HZ_BITSHIFT         (9U)
#define ICM40609D_AAF_441HZ_DELT             (10U)
#define ICM40609D_AAF_441HZ_DELTSQR          (100U)
#define ICM40609D_AAF_441HZ_BITSHIFT         (8U)
#define ICM40609D_AAF_488HZ_DELT             (11U)
#define ICM40609D_AAF_488HZ_DELTSQR          (122U)
#define ICM40609D_AAF_488HZ_BITSHIFT         (8U)
#define ICM40609D_AAF_536HZ_DELT             (12U)
#define ICM40609D_AAF_536HZ_DELTSQR          (144U)
#define ICM40609D_AAF_536HZ_BITSHIFT         (8U)
#define ICM40609D_AAF_585HZ_DELT             (13U)
#define ICM40609D_AAF_585HZ_DELTSQR          (170U)
#define ICM40609D_AAF_585HZ_BITSHIFT         (8U)
#define ICM40609D_AAF_634HZ_DELT             (14U)
#define ICM40609D_AAF_634HZ_DELTSQR          (196U)
#define ICM40609D_AAF_634HZ_BITSHIFT         (7U)
#define ICM40609D_AAF_684HZ_DELT             (15U)
#define ICM40609D_AAF_684HZ_DELTSQR          (224U)
#define ICM40609D_AAF_684HZ_BITSHIFT         (7U)
#define ICM40609D_AAF_734HZ_DELT             (16U)
#define ICM40609D_AAF_734HZ_DELTSQR          (256U)
#define ICM40609D_AAF_734HZ_BITSHIFT         (7U)
#define ICM40609D_AAF_785HZ_DELT             (17U)
#define ICM40609D_AAF_785HZ_DELTSQR          (288U)
#define ICM40609D_AAF_785HZ_BITSHIFT         (7U)
#define ICM40609D_AAF_837HZ_DELT             (18U)
#define ICM40609D_AAF_837HZ_DELTSQR          (324U)
#define ICM40609D_AAF_837HZ_BITSHIFT         (7U)
#define ICM40609D_AAF_890HZ_DELT             (19U)
#define ICM40609D_AAF_890HZ_DELTSQR          (360U)
#define ICM40609D_AAF_890HZ_BITSHIFT         (6U)
#define ICM40609D_AAF_943HZ_DELT             (20U)
#define ICM40609D_AAF_943HZ_DELTSQR          (400U)
#define ICM40609D_AAF_943HZ_BITSHIFT         (6U)
#define ICM40609D_AAF_997HZ_DELT             (21U)
#define ICM40609D_AAF_997HZ_DELTSQR          (440U)
#define ICM40609D_AAF_997HZ_BITSHIFT         (6U)

// GYRO_CONFIG_STATIC10: εύρος notch (τα υπόλοιπα bits κρατούν τη reset τιμή τους)
#define ICM40609D_GYRO_NF_BW_1449HZ          (0x01U)
#define ICM40609D_GYRO_NF_BW_680HZ           (0x11U)
#define ICM40609D_GYRO_NF_BW_329HZ           (0x21U)
#define ICM40609D_GYRO_NF_BW_162HZ           (0x31U)
#define ICM40609D_GYRO_NF_BW_80HZ            (0x41U)
#define ICM40609D_GYRO_NF_BW_40HZ            (0x51U)
#define ICM40609D_GYRO_NF_BW_20HZ            (0x61U)
#define ICM40609D_GYRO_NF_BW_10HZ            (0x71U)

// GYRO_CONFIG_STATIC9: 9ο bit και επιλογή κλίμακας του COSWZ (κέντρο notch 1 έως 3 kHz)
#define ICM40609D_GYRO_X_NF_COSWZ_8          (0x01U)
#define ICM40609D_GYRO_Y_NF_COSWZ_8          (0x02U)
#define ICM40609D_GYRO_Z_NF_COSWZ_8          (0x04U)
#define ICM40609D_GYRO_X_NF_COSWZ_SEL        (0x08U)
#define ICM40609D_GYRO_Y_NF_COSWZ_SEL        (0x10U)
#define ICM40609D_GYRO_Z_NF_COSWZ_SEL        (0x20U)

// SELF_TEST_CONFIG
#define ICM40609D_ST_GYRO_X                  (0x01U)
#define ICM40609D_ST_GYRO_Y                  (0x02U)
#define ICM40609D_ST_GYRO_Z                  (0x04U)
#define ICM40609D_ST_ACCEL_X                 (0x08U)
#define ICM40609D_ST_ACCEL_Y                 (0x10U)
#define ICM40609D_ST_ACCEL_Z                 (0x20U)
#define ICM40609D_ST_ACCEL_POWER             (0x40U)     // Απαραίτητο για accel self-test, μηδενισμός στο τέλος

// TMST_CONFIG, μαζί με το TMST_CONFIG_BASE
#define ICM40609D_TMST_CONFIG_BASE           (0x20U)     // Reserved bits με τη reset τιμή τους
#define ICM40609D_TMST_EN                    (0x01U)
#define ICM40609D_TMST_FSYNC_EN              (0x02U)
#define ICM40609D_TMST_DELTA_EN              (0x04U)     // Χρόνος από το προηγούμενο δείγμα
#define ICM40609D_TMST_RES_16US              (0x08U)     // Ανάλυση 16 us αντί για 1 us
#define ICM40609D_TMST_TO_REGS_EN            (0x10U)     // Επιτρέπει ανάγνωση από τους TMSTVAL0..2

// FSYNC_CONFIG
#define ICM40609D_FSYNC_FALLING_EDGE         (0x01U)
#define ICM40609D_FSYNC_CLEAR_ON_READ        (0x02U)
#define ICM40609D_FSYNC_TAG_NONE             (0x00U)
#define ICM40609D_FSYNC_TAG_TEMP             (0x10U)
#define ICM40609D_FSYNC_TAG_GYRO_X           (0x20U)
#define ICM40609D_FSYNC_TAG_GYRO_Y           (0x30U)
#define ICM40609D_FSYNC_TAG_GYRO_Z           (0x40U)
#define ICM40609D_FSYNC_TAG_ACCEL_X          (0x50U)
#define ICM40609D_FSYNC_TAG_ACCEL_Y          (0x60U)
#define ICM40609D_FSYNC_TAG_ACCEL_Z          (0x70U)

// FIFO_CONFIG bits 7:6
#define ICM40609D_FIFO_MODE_BYPASS           (0x00U)
#define ICM40609D_FIFO_MODE_STREAM           (0x40U)
#define ICM40609D_FIFO_MODE_STOP_ON_FULL     (0x80U)

// FIFO_CONFIG1
#define ICM40609D_FIFO_ACCEL_EN              (0x01U)
#define ICM40609D_FIFO_GYRO_EN               (0x02U)
#define ICM40609D_FIFO_TEMP_EN               (0x04U)
#define ICM40609D_FIFO_TMST_FSYNC_EN         (0x08U)
#define ICM40609D_FIFO_WM_GT_TH              (0x20U)
#define ICM40609D_FIFO_RESUME_PARTIAL_RD     (0x40U)

// Header πακέτου FIFO
#define ICM40609D_FIFO_HEADER_ODR_GYRO       (0x01U)     // Άλλαξε το ODR του gyro
#define ICM40609D_FIFO_HEADER_ODR_ACCEL      (0x02U)     // Άλλαξε το ODR του accel
#define ICM40609D_FIFO_HEADER_TMST_MASK      (0x0CU)
#define ICM40609D_FIFO_HEADER_TMST_ODR       (0x08U)
#define ICM40609D_FIFO_HEADER_TMST_FSYNC     (0x0CU)
#define ICM40609D_FIFO_HEADER_GYRO           (0x20U)
#define ICM40609D_FIFO_HEADER_ACCEL          (0x40U)
#define ICM40609D_FIFO_HEADER_EMPTY          (0x80U)
#define ICM40609D_FIFO_PACKET_LEN_SINGLE     (8U)        // Μόνο accel ή μόνο gyro
#define ICM40609D_FIFO_PACKET_LEN_FULL       (16U)       // Accel, gyro, θερμοκρασία και timestamp
#define ICM40609D_FIFO_BUFFER_LEN            (2080U)     // Μέγιστο μέγεθος buffer για πλήρη ανάγνωση
#define ICM40609D_FIFO_TEMP_SENS             (2.07f)     // °C = (FIFO_TEMP_DATA / 2.07) + 25

// ############### ΤΕΛΟΣ ΠΡΟΑΙΡΕΤΙΚΩΝ ΛΕΙΤΟΥΡΓΙΩΝ #######################

// Ρυθμίσεις που δίνει ο χρήστης στο initialization
typedef struct
{
    GPIO_TypeDef *cs_port;           // Port του CS (π.χ. GPIOA)
    uint16_t cs_pin;                 // Pin του CS (π.χ. GPIO_PIN_4)
    uint8_t  gyro_config0_val;       // Κλίμακα | ODR του gyro
    uint8_t  accel_config0_val;      // Κλίμακα | ODR του accel
    uint8_t  gyro_config1_val;       // Φίλτρο θερμοκρασίας | τάξη φίλτρου gyro
    uint8_t  gyro_accel_config0_val; // Εύρος ζώνης φίλτρων accel και gyro
    uint8_t  accel_config1_val;      // Τάξη φίλτρου accel
    uint32_t timeout_ms;             // Timeout (ms) για τις κλήσεις HAL SPI
} ICM40609D_InitCfg_t;

// Raw μετρήσεις (16-bit συμπλήρωμα ως προς 2), με τη σειρά που τις στέλνει ο αισθητήρας
typedef struct
{
    GPIO_TypeDef *cs_port;   // Port του CS (π.χ. GPIOA)
    uint16_t cs_pin;         // Pin του CS (π.χ. GPIO_PIN_4)
    int16_t  raw_temp;       // Θερμοκρασία
    int16_t  raw_accel_x;    // Επιτάχυνση X, Y, Z
    int16_t  raw_accel_y;
    int16_t  raw_accel_z;
    int16_t  raw_gyro_x;     // Γωνιακή ταχύτητα X, Y, Z
    int16_t  raw_gyro_y;
    int16_t  raw_gyro_z;
} ICM40609D_Data_t;

// Σφάλμα ηρεμίας (offset) κάθε άξονα, όπως μετριέται στο calibration
typedef struct
{
    float gyro_offset_x_dps;   // Gyro X, Y, Z σε deg/s
    float gyro_offset_y_dps;
    float gyro_offset_z_dps;
    float accel_offset_x_g;    // Accel X, Y, Z σε g
    float accel_offset_y_g;
    float accel_offset_z_g;
} ICM40609D_Calib_t;

// Κατάσταση της ανάγνωσης με interrupt
typedef enum
{
    ICM40609D_IT_IDLE = 0,   // Καμία μεταφορά, έτοιμος για νέα ανάγνωση
    ICM40609D_IT_BUSY,       // Μεταφορά σε εξέλιξη
    ICM40609D_IT_DONE,       // Νέες μετρήσεις έτοιμες
    ICM40609D_IT_ERROR       // Η μεταφορά απέτυχε
} ICM40609D_IT_State_t;

#ifdef __cplusplus
extern "C" {
#endif

// Εκτελούνται μία φορά στην αρχή, με polling (ΝΑ ΣΥΖΗΤΗΣΟΥΜΕ ΓΙΑ ΤΟ ACCEL CALIBRATION!!!)
HAL_StatusTypeDef ICM40609D_Init_IT(SPI_HandleTypeDef *hspi, const ICM40609D_InitCfg_t *cfg);
HAL_StatusTypeDef ICM40609D_Calibrate_IT(SPI_HandleTypeDef *hspi, const ICM40609D_InitCfg_t *cfg, ICM40609D_Calib_t *cal);

// Ξεκινά την ανάγνωση όλων των μετρήσεων με interrupt
HAL_StatusTypeDef ICM40609D_GetSensors_IT(SPI_HandleTypeDef *hspi, ICM40609D_Data_t *data);

// Μετατροπή raw σε φυσικές μονάδες (η κλίμακα προκύπτει από την τιμή του αντίστοιχου CONFIG0)
float ICM40609D_GetAccel_g_IT(int16_t raw_accel, uint8_t accel_config0_val, float offset_g);
float ICM40609D_GetGyro_dps_IT(int16_t raw_gyro, uint8_t gyro_config0_val, float offset_dps);
float ICM40609D_GetTemp_C_IT(int16_t raw_temp);

// Κατάσταση της ανάγνωσης με interrupt
ICM40609D_IT_State_t ICM40609D_GetITState(void);
void ICM40609D_ClearITState(void);   // Επαναφορά σε IDLE μετά από DONE ή ERROR

// Καλούνται μέσα από τα HAL callbacks του SPI
void ICM40609D_onTxRxCplt_IT(SPI_HandleTypeDef *hspi);
void ICM40609D_onError_IT(SPI_HandleTypeDef *hspi);

#ifdef __cplusplus
}
#endif

#endif // ICM40609D_IT_H

