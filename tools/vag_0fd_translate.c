#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

// ===== VAG CRC8 (POLY = 0x2F, ESP21 magic XOR) =====
// Based on the reference vag-crc-filereader.c implementation
uint8_t vag_crc_esp21(const uint8_t *data, int len, uint8_t counter) {
    
    // Magic bytes for ESP21 (pre-XORed with 0xBA in the reference)
    static const uint8_t magicBytes[16] = {
        0xA3, 0xA9, 0x66, 0x13, 0x85, 0x1F, 0x0D, 0x37,
        0xF0, 0xC2, 0x8E, 0xA1, 0x38, 0xB1, 0x4E, 0xD9
    };
    
    // CRITICAL FIX: Initial value must be 0x00, not 0xFF!
    uint8_t crc = 0x00; 

    // Process the payload bytes
    for (int i = 0; i < len; ++i) { 
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x80)
                crc = (crc << 1) ^ 0x2F;
            else
                crc = crc << 1;
        }
    }

    // Apply the magic byte XOR based on the alive counter (lower nibble)
    return crc ^ magicBytes[counter & 0x0F];
}

// Build the payload array exactly as the reference code does
void build_payload(uint8_t *payload, const uint8_t *frame) {
    // payload[0] = high nibble of D2 (counter byte), keeping lower nibble zero
    payload[0] = frame[1] & 0xF0;
    // payload[1..6] = D3 through D8
    for (int i = 0; i < 6; i++) {
        payload[i + 1] = frame[i + 2];
    }
    // payload[7] = virtual 0x00 byte
    payload[7] = 0x00;
}

// Global variables for CSV parsing
double timestamp;
uint32_t id;
char extended_str[8];
char dir_str[4];
uint8_t bus, len;
uint8_t data[8];

// ===== Process one CSV line =====
void processLine(char *line, FILE *out, uint8_t *counter) {
    int assigned = sscanf(line, "%lf,%x,%7[^,],%3[^,],%hhu,%hhu,%hhx,%hhx,%hhx,%hhx,%hhx,%hhx,%hhx,%hhx",
               &timestamp, &id, extended_str, dir_str, &bus, &len, 
               &data[0], &data[1], &data[2], &data[3],
               &data[4], &data[5], &data[6], &data[7]);

    if (assigned != 14) {
        return; // Skip header or malformed lines
    }

    if (id == 0x288) {
        // Extract engine speed from D4 (byte index 3)
        uint8_t src_byte3 = data[3];
        float speed_kph = (float)src_byte3 * 1.28f;
        uint16_t speed_eps = (uint16_t)roundf(speed_kph * 100.0f);

        // Build 0x0FD frame
        uint8_t frame[8] = {0};
        
        // D2 (index 1) = Counter in lower nibble, high nibble can be data (set to 0xD for now)
        frame[1] = 0xD0 | (*counter & 0x0F);
        
        // D3-D8 payload bytes
        frame[2] = 0x1F;
        frame[3] = 0x82;
        frame[4] = (uint8_t)(speed_eps & 0xFF);         // Speed Low
        frame[5] = (uint8_t)((speed_eps >> 8) & 0xFF);  // Speed High
        frame[6] = 0x00;
        frame[7] = 0x00;
        
        // Build payload array exactly as reference code does
        uint8_t payload[8];
        build_payload(payload, frame);
        
        // Calculate CRC over the 8-byte payload (includes virtual 0x00)
        frame[0] = vag_crc_esp21(payload, 8, *counter);

        // Output in SavvyCAN format
        fprintf(out, "%.6f,000000FD,false,Tx,0,8,"
                "%02X,%02X,%02X,%02X,%02X,%02X,%02X,%02X\n",
                timestamp,
                frame[0], frame[1], frame[2], frame[3],
                frame[4], frame[5], frame[6], frame[7]);

        // Increment counter (0-15 wraparound)
        (*counter)++;
        if (*counter > 0x0F) *counter = 0x00;
    }
}

// ===== Verification function =====
void verify_log(const char *filename) {
    FILE *fp = fopen(filename, "r");
    if (!fp) {
        printf("Could not open verification file: %s\n", filename);
        return;
    }
    
    printf("\n=== Verifying CRC against reference log ===\n");
    
    char line[1024];
    int line_num = 0;
    int crc_ok = 0;
    int crc_fail = 0;
    
    // Skip header
    fgets(line, sizeof(line), fp);
    
    while (fgets(line, sizeof(line), fp)) {
        line_num++;
        
        double ts;
        uint32_t msg_id;
        uint8_t msg_data[8];
        
        int assigned = sscanf(line, "%lf,%x,%*[^,],%*[^,],%*hhu,%*hhu,%hhx,%hhx,%hhx,%hhx,%hhx,%hhx,%hhx,%hhx",
                   &ts, &msg_id,
                   &msg_data[0], &msg_data[1], &msg_data[2], &msg_data[3],
                   &msg_data[4], &msg_data[5], &msg_data[6], &msg_data[7]);
        
        if (assigned != 10 || msg_id != 0x0FD) continue;
        
        // Extract CRC and counter from message
        uint8_t crc_from_can = msg_data[0];
        uint8_t counter = msg_data[1] & 0x0F;
        
        // Build payload
        uint8_t payload[8];
        payload[0] = msg_data[1] & 0xF0;
        for (int i = 0; i < 6; i++) {
            payload[i + 1] = msg_data[i + 2];
        }
        payload[7] = 0x00;
        
        // Calculate CRC
        uint8_t crc_calculated = vag_crc_esp21(payload, 8, counter);
        
        if (crc_calculated == crc_from_can) {
            crc_ok++;
        } else {
            crc_fail++;
            if (crc_fail <= 5) { // Show first 5 failures
                printf("Line %d: CRC mismatch - CAN: 0x%02X, Calc: 0x%02X, Counter: 0x%X\n",
                       line_num, crc_from_can, crc_calculated, counter);
            }
        }
    }
    
    fclose(fp);
    printf("Verification complete: %d OK, %d FAIL\n", crc_ok, crc_fail);
    if (crc_ok > 0 && crc_fail == 0) {
        printf("✓ SUCCESS: All CRCs match!\n");
    }
}

int main(int argc, char *argv[]) {
    if (argc < 2) {
        printf("Usage: %s <input_log.csv> [output_translated.csv] [--verify reference.csv]\n", argv[0]);
        printf("\nModes:\n");
        printf("  Translate: %s input.csv output.csv\n", argv[0]);
        printf("  Verify:    %s --verify reference.csv\n", argv[0]);
        return 1;
    }

    // Verification mode
    if (argc >= 3 && strcmp(argv[1], "--verify") == 0) {
        verify_log(argv[2]);
        return 0;
    }

    // Translation mode
    if (argc < 3) {
        printf("Error: output filename required for translation\n");
        return 1;
    }

    FILE *in = fopen(argv[1], "r");
    if (!in) {
        printf("Error: could not open input file %s\n", argv[1]);
        return 1;
    }

    FILE *out = fopen(argv[2], "w");
    if (!out) {
        printf("Error: could not create output file %s\n", argv[2]);
        fclose(in);
        return 1;
    }

    // Write header
    fprintf(out, "Time Stamp,ID,Extended,Dir,Bus,LEN,D1,D2,D3,D4,D5,D6,D7,D8\n");

    printf("Translating 0x288 -> 0x0FD...\n");
    uint8_t counter = 0x00; // Start at 0, not 0xD0
    char line[1024];
    
    // Skip header
    fgets(line, sizeof(line), in);

    while (fgets(line, sizeof(line), in)) {
        processLine(line, out, &counter);
    }

    fclose(in);
    fclose(out);
    printf("Translation complete. Output written to %s\n", argv[2]);
    
    // Auto-verify if verification file provided
    if (argc >= 4) {
        printf("\nAuto-verifying against: %s\n", argv[3]);
        verify_log(argv[3]);
    }
    
    return 0;
}