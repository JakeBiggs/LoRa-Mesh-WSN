/**
 * @file ECC.h
 * @brief Revised ECC implementation using Curve25519 with improved arithmetic.
 *
 * This implementation provides key generation, scalar multiplication,
 * and shared secret computation. Field arithmetic is implemented in 8 32-bit limbs.
 */

 #pragma once

 #include <cstdint>
 #include <vector>
 #include <array>
 #include <string>
 #include <utility>
 #include <cstring>
 #include <cassert>
 
 // Type alias for byte array.
 using ByteArray = std::vector<uint8_t>;
 void print_bytes(const uint8_t *data, const char *label);
 /* --------------------------------------------------------------------------
    Definitions and Constants.
    -------------------------------------------------------------------------- */
 
 // p = 2^255 - 19, represented as 8 32-bit limbs (little-endian).
 static constexpr uint32_t P_LIMBS[8] = {
     0xFFFFFFED, 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF,
     0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF, 0x7FFFFFFF
 };
 
 // a24 for Curve25519: (486662-2)/4 = 121665.
 static constexpr uint32_t A24 = 121665;
 
 // External representation: base point (x = 9) in 32 bytes.
 constexpr uint8_t BASE_POINT[32] = { 9 };
 
 /* --------------------------------------------------------------------------
    Helper Functions for Conversions.
    -------------------------------------------------------------------------- */
 
 // Convert a 32-byte little-endian array into 8 32-bit limbs.
 static void bytes_to_limbs(const uint8_t bytes[32], uint32_t limbs[8]) {
     for (int i = 0; i < 8; i++) {
         limbs[i] = ((uint32_t)bytes[i*4]) |
                    ((uint32_t)bytes[i*4+1] << 8) |
                    ((uint32_t)bytes[i*4+2] << 16) |
                    ((uint32_t)bytes[i*4+3] << 24);
     }
 }
 
 // Convert 8 32-bit limbs (little-endian) back into a 32-byte array.
 static void limbs_to_bytes(const uint32_t limbs[8], uint8_t bytes[32]) {
     for (int i = 0; i < 8; i++) {
         bytes[i*4]     = limbs[i] & 0xFF;
         bytes[i*4 + 1] = (limbs[i] >> 8) & 0xFF;
         bytes[i*4 + 2] = (limbs[i] >> 16) & 0xFF;
         bytes[i*4 + 3] = (limbs[i] >> 24) & 0xFF;
     }
 }
 
 /* --------------------------------------------------------------------------
    Constant-Time Conditional Swap.
    -------------------------------------------------------------------------- */
 static void cswap(uint8_t a[32], uint8_t b[32], bool swap) {
     uint8_t mask = -(uint8_t)swap; // mask = 0xFF if swap true, else 0x00.
     for (int i = 0; i < 32; i++) {
         uint8_t diff = mask & (a[i] ^ b[i]);
         a[i] ^= diff;
         b[i] ^= diff;
     }
 }
 
 /* --------------------------------------------------------------------------
    Revised Field Arithmetic using 8 32-bit limbs.
    -------------------------------------------------------------------------- */
 
 // Modular addition: c = a + b mod p.
 static void add_mod(const uint32_t a[8], const uint32_t b[8], uint32_t c[8]) {
     uint64_t carry = 0;
     for (int i = 0; i < 8; i++) {
         carry = (uint64_t)a[i] + b[i] + (carry >> 32);
         c[i] = (uint32_t)carry;
     }
     // Conditionally subtract p if c >= p.
     uint32_t t[8];
     uint64_t borrow = 0;
     for (int i = 0; i < 8; i++) {
         uint64_t diff = (uint64_t)c[i] + 0x100000000ULL - P_LIMBS[i] - borrow;
         t[i] = (uint32_t)(diff & 0xFFFFFFFFULL);
         // diff < 0x100000000 means a borrow occurred.
         borrow = (diff >> 32) ^ 1;  
     }
     if (borrow == 0) {
         for (int i = 0; i < 8; i++) {
             c[i] = t[i];
         }
     }
 }
 
 // Modular subtraction: c = a - b mod p.
 static void sub_mod(const uint32_t a[8], const uint32_t b[8], uint32_t c[8]) {
     int64_t borrow = 0;
     for (int i = 0; i < 8; i++) {
         int64_t diff = (int64_t)a[i] - b[i] - borrow;
         if (diff < 0) {
             diff += 0x100000000LL;
             borrow = 1;
         } else {
             borrow = 0;
         }
         c[i] = (uint32_t)diff;
     }
     // If underflow occurred, add p back.
     if (borrow) {
         uint64_t carry = 0;
         for (int i = 0; i < 8; i++) {
             carry = (uint64_t)c[i] + P_LIMBS[i] + (carry >> 32);
             c[i] = (uint32_t)carry;
         }
     }
 }
 

/* --------------------------------------------------------------------------
   Normalize a field element to ensure it's in canonical form.
   -------------------------------------------------------------------------- */
static void normalize(uint8_t *x) {
    uint8_t minusp[32];
    uint16_t c;
    int i;

    // Reduce using 2^255 = 19 mod p
    c = (x[31] >> 7) * 19;
    x[31] &= 127;

    for (i = 0; i < 32; i++) {
        c += x[i];
        x[i] = c;
        c >>= 8;
    }

    // The number is now less than 2^255 + 18, therefore less than 2p
    // Try subtracting p, and conditionally load the subtracted value if no underflow
    c = 19;

    for (i = 0; i < 31; i++) {
        c += x[i];
        minusp[i] = c;
        c >>= 8;
    }

    c += ((uint16_t)x[31]) - 128;
    minusp[31] = c;

    // Load x-p if no underflow (c >= 0)
    uint8_t mask = -(uint8_t)((c >> 15) & 1);
    for (i = 0; i < 32; i++) {
        x[i] ^= mask & (minusp[i] ^ x[i]);
    }
}

/* --------------------------------------------------------------------------
   Field Arithmetic Operations based on reference implementation.
   -------------------------------------------------------------------------- */

// Field addition: res = a + b mod p
void add_mod_p(uint8_t res[32], const uint8_t a[32], const uint8_t b[32]) {
    uint16_t c = 0;
    int i;

    // Add
    for (i = 0; i < 32; i++) {
        c >>= 8;
        c += ((uint16_t)a[i]) + ((uint16_t)b[i]);
        res[i] = c;
    }

    // Reduce with 2^255 = 19 mod p
    res[31] &= 127;
    c = (c >> 7) * 19;

    for (i = 0; i < 32; i++) {
        c += res[i];
        res[i] = c;
        c >>= 8;
    }
}

// Field subtraction: res = a - b mod p
void sub_mod_p(uint8_t res[32], const uint8_t a[32], const uint8_t b[32]) {
    uint32_t c = 0;
    int i;

    // Calculate a + 2p - b to avoid underflow
    c = 218;  // This is 2*19 = 38, but we add 256-38 = 218 to ensure carries work
    for (i = 0; i < 31; i++) {
        c += 65280 + ((uint32_t)a[i]) - ((uint32_t)b[i]);
        res[i] = c;
        c >>= 8;
    }

    c += ((uint32_t)a[31]) - ((uint32_t)b[31]);
    res[31] = c & 127;
    c = (c >> 7) * 19;

    for (i = 0; i < 32; i++) {
        c += res[i];
        res[i] = c;
        c >>= 8;
    }
}

// Field multiplication: res = a * b mod p
void mul_mod_p(uint8_t res[32], const uint8_t a[32], const uint8_t b[32]) {
    uint64_t product[64] = {0};

    // Compute full 512-bit product
    for (int i = 0; i < 32; i++) {
        for (int j = 0; j < 32; j++) {
            product[i + j] += ((uint64_t)a[i]) * ((uint64_t)b[j]);
        }
    }

    // Propagate carries
    for (int i = 0; i < 63; i++) {
        product[i + 1] += product[i] >> 8;
        product[i] &= 0xff;
    }

    // Perform partial reduction modulo p = 2^255 - 19
    for (int i = 32; i < 64; i++) {
        product[i - 32] += 38 * product[i];
    }

    // Propagate carries again
    for (int i = 0; i < 31; i++) {
        product[i + 1] += product[i] >> 8;
        product[i] &= 0xff;
    }

    // Final reduction step: fold bit 255 into bit 0 via 2^255 = 19 mod p.
    // Propagation can push a fresh carry into bit 255, so repeat the
    // fold+propagate cycle (two rounds covers a full 512-bit product).
    for (int round = 0; round < 2; round++) {
        for (int i = 0; i < 31; i++) {
            product[i + 1] += product[i] >> 8;
            product[i] &= 0xff;
        }
        uint64_t carry = product[31] >> 7;
        product[31] &= 0x7f;
        product[0] += 19 * carry;
    }

    // Final carry propagation
    for (int i = 0; i < 31; i++) {
        product[i + 1] += product[i] >> 8;
        product[i] &= 0xff;
    }
    product[31] &= 0x7f;

    // Copy result
    for (int i = 0; i < 32; i++) {
        res[i] = product[i];
    }

    // Debug print
    print_bytes(res, "mul_mod_p result: ");
}

/**
 * @brief Modular inversion for Curve25519
 * Computes a^(-1) mod p, where p = 2^255 - 19
 */
void mod_inv(uint8_t res[32], const uint8_t a[32]) {
    uint8_t u[32], v[32];
    std::memset(u, 0, 32);
    u[0] = 1;  // u = 1
    std::memcpy(v, a, 32);  // v = a

    // Debug print
    print_bytes(a, "mod_inv input: ");

    // Compute a^(p-2) mod p using Fermat's Little Theorem
    for (int i = 254; i >= 0; i--) {
        // Square u
        mul_mod_p(u, u, u);

        // Determine if bit i in p-2 is set
        bool bit_set = (i == 0 || i == 1 || i == 3 || (i >= 5));

        if (bit_set) {
            // u = u * v
            uint8_t temp[32];
            std::memcpy(temp, u, 32);
            mul_mod_p(u, temp, v);
        }
    }

    // Copy final result
    std::memcpy(res, u, 32);

    // Debug print
    print_bytes(res, "mod_inv result: ");
}

/* --------------------------------------------------------------------------
    High-Level Functions.
    -------------------------------------------------------------------------- */
 
 /**
  * @brief Clamps a private key according to Curve25519.
  */
 void clamp_private_key(uint8_t private_key[32]) {
     private_key[0] &= 248;
     private_key[31] &= 127;
     private_key[31] |= 64;
 }
 
 /**
  * @brief Copies a 32-byte array.
  */
 void copy32(uint8_t dest[32], const uint8_t src[32]) {
     std::memcpy(dest, src, 32);
 }
 
 /**
  * @brief Compares two 32-byte arrays.
  */
 bool is_equal(const uint8_t a[32], const uint8_t b[32]) {
     return std::memcmp(a, b, 32) == 0;
 }
 

/**
 * @brief Scalar multiplication using the Montgomery ladder.
 * Computes result = scalar * point following RFC7748.
 * @param result 32-byte output (u-coordinate).
 * @param scalar 32-byte scalar (private key, clamped).
 * @param point 32-byte u-coordinate input.
 */
void scalar_mult(uint8_t result[32], const uint8_t scalar[32], const uint8_t point[32]) {
    // Create clamped scalar
    uint8_t k[32];
    std::memcpy(k, scalar, 32);
    k[0] &= 248;
    k[31] &= 127;
    k[31] |= 64;
    
    // Initialize working variables exactly as in RFC7748
    uint8_t x1[32], x2[32], z2[32], x3[32], z3[32];
    std::memcpy(x1, point, 32);
    std::memset(x2, 0, 32); x2[0] = 1;
    std::memset(z2, 0, 32);
    std::memcpy(x3, point, 32);
    std::memset(z3, 0, 32); z3[0] = 1;
    
    uint8_t swap = 0;
    
    // Process bits from most significant to least
    for (int t = 254; t >= 0; t--) {
        // Extract bit t
        uint8_t k_t = (k[t >> 3] >> (t & 7)) & 1;
        
        // Update swap value
        swap ^= k_t;
        
        // Conditional swap
        cswap(x2, x3, swap);
        cswap(z2, z3, swap);
        
        // Set new swap value
        swap = k_t;
        
        // Temporary variables for ladder step
        uint8_t A[32], B[32], C[32], D[32], E[32], AA[32], BB[32], DA[32], CB[32], temp[32], temp2[32];
        
        // Montgomery ladder step following RFC7748 exactly
        add_mod_p(A, x2, z2);      // A = x_2 + z_2
        sub_mod_p(B, x2, z2);      // B = x_2 - z_2
        add_mod_p(C, x3, z3);      // C = x_3 + z_3
        sub_mod_p(D, x3, z3);      // D = x_3 - z_3
        mul_mod_p(AA, A, A);       // AA = A²
        mul_mod_p(BB, B, B);       // BB = B²
        sub_mod_p(E, AA, BB);      // E = AA - BB
        mul_mod_p(DA, D, A);       // DA = D·A
        mul_mod_p(CB, C, B);       // CB = C·B
        
        add_mod_p(temp, DA, CB);   
        mul_mod_p(x3, temp, temp); // x_3 = (DA+CB)²
        
        sub_mod_p(temp, DA, CB);  
        mul_mod_p(temp2, temp, temp); // temp2 = (DA-CB)²
        mul_mod_p(z3, x1, temp2);  // z_3 = x_1·(DA-CB)²
        
        mul_mod_p(x2, AA, BB);     // x_2 = AA·BB
        
        // Create a24 as a proper 32-byte array
        uint8_t a24[32] = {0};
        a24[0] = A24 & 0xFF;
        a24[1] = (A24 >> 8) & 0xFF;
        a24[2] = (A24 >> 16) & 0xFF;
        a24[3] = (A24 >> 24) & 0xFF;
        
        mul_mod_p(temp, a24, E);     // temp = a24·E
        add_mod_p(temp2, AA, temp);  // temp2 = AA + a24·E
        mul_mod_p(z2, E, temp2);     // z_2 = E·(AA + a24·E)
    }
    
    // Final conditional swap
    cswap(x2, x3, swap);
    cswap(z2, z3, swap);
    
    // Invert z2 and compute final result
    uint8_t z2_inv[32];
    mod_inv(z2_inv, z2);
    mul_mod_p(result, x2, z2_inv);
}
 

/**
  * @brief Generates a public/private key pair.
  * @return Pair of 32-byte arrays: {private_key, public_key}
  */
 std::pair<std::array<uint8_t, 32>, std::array<uint8_t, 32>> generate_keys() {
     std::array<uint8_t, 32> private_key, public_key;
     for (int i = 0; i < 32; ++i) {
         private_key[i] = (uint8_t)esp_random();
     }
     clamp_private_key(private_key.data());
     scalar_mult(public_key.data(), private_key.data(), BASE_POINT);
     return {private_key, public_key};
 }
 
 /**
  * @brief Computes the shared secret using a local private key and a peer's public key.
  */
 std::array<uint8_t, 32> compute_shared_secret(
     const std::array<uint8_t, 32> &private_key,
     const std::array<uint8_t, 32> &other_public_key)
 {
     std::array<uint8_t, 32> shared_secret;
     scalar_mult(shared_secret.data(), private_key.data(), other_public_key.data());
     return shared_secret;
 }
 
 /* --------------------------------------------------------------------------
    Helper Functions for Testing.
    -------------------------------------------------------------------------- */
 
// Convert a hex string to a 32-byte array (RFC7748 uses little-endian wire format,
// so byte 0 of the array is the FIRST hex pair -- no byte reversal needed)
std::array<uint8_t, 32> hex_to_bytes(const std::string &hex) {
    assert(hex.size() == 64);
    std::array<uint8_t, 32> bytes{};
    
    // Parse hex string directly: hex[0..1] -> bytes[0] (LSB first, per RFC7748)
    for (size_t i = 0; i < 32; i++) {
        std::string byteString = hex.substr(i * 2, 2);
        bytes[i] = (uint8_t)std::stoul(byteString, nullptr, 16);
    }
    return bytes;
}

// Convert bytes to a hex string (RFC7748 little-endian wire format: bytes[0] first)
std::string bytes_to_hex(const std::array<uint8_t, 32> &bytes) {
    std::string result;
    result.reserve(64);
    char hex[3];
    
    // Print bytes in array order (LSB first, per RFC7748)
    for (int i = 0; i < 32; i++) {
        sprintf(hex, "%02x", bytes[i]);
        result += hex;
    }
    return result;
}
 
// Print a 32-byte array in hex (using Serial for ESP32).
void print_bytes(const uint8_t *data, const char *label) {
    Serial.print(label);
    for (int i = 31; i >= 0; i--) {
        if (data[i] < 16) Serial.print("0");
        Serial.print(data[i], HEX);
    }
    Serial.println();
}
 
 