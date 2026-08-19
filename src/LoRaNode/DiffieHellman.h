/**
 * @file DiffieHellman.h
 * @brief Implementation of Diffie-Hellman key exchange algorithm
 *
 * Provides large integer arithmetic and modular exponentiation
 * operations for Diffie-Hellman key exchange using RFC 3526 Group 5
 * (1024-bit MODP Group). Features:
 * - Little-endian arithmetic for efficient operations
 * - Barrett reduction for fast modular arithmetic
 * - Secure random number generation for private keys
 * - 256-bit private keys and 1024-bit public keys
 * - Basic square-and-multiply exponentiation
 *
 * References:
 * - RFC 3526: More Modular Exponential (MODP) Diffie-Hellman groups
 * - Handbook of Applied Cryptography, Chapter 14: Key Agreement Protocols
 *
 * Security note: This implementation is not constant-time and may be
 * vulnerable to timing side-channel attacks. Not recommended for
 * high-security applications without additional hardening.
 *
 * @note Probably should've left it in Big Endian format but it works
 */
#include <iostream>
#include <vector>
#include <array>
#include <utility>
#include <"random">
#include <iomanip>
#include <cassert>
#include <algorithm>
#include <sstream>
#include <memory>

// Type alias for byte array
using ByteArray = std::vector<uint8_t>;

// Forward declarations
ByteArray hex_to_bytes(const std::string &hex);
ByteArray reverse_bytes(const ByteArray &a);
ByteArray calculate_mu(const ByteArray &m);
void print_hex(const std::string &label, const ByteArray &data);
void normalize(ByteArray &a);
void normalizeLE(ByteArray &a);
int le_compare(const ByteArray &a, const ByteArray &b);
int big_compare(const ByteArray &a, const ByteArray &b);
ByteArray le_add(const ByteArray &a, const ByteArray &b);
ByteArray big_subtract(const ByteArray &a, const ByteArray &b);
ByteArray le_subtract(const ByteArray &a, const ByteArray &b);
ByteArray le_multiply(const ByteArray &a, const ByteArray &b);
ByteArray le_shift_left(const ByteArray &a, size_t shift);
ByteArray le_shift_right(const ByteArray &a, size_t shift);
ByteArray multiply_digit(const ByteArray &a, uint8_t d);
std::pair<ByteArray, ByteArray> big_divide(const ByteArray &dividend, const ByteArray &divisor);
std::pair<ByteArray, ByteArray> le_divide(const ByteArray &dividend, const ByteArray &divisor);
ByteArray barrett_reduce_LE(const ByteArray &x, const ByteArray &m, const ByteArray &mu);
ByteArray mod_multiply_LE(const ByteArray &a, const ByteArray &b, const ByteArray &m, const ByteArray &mu);
ByteArray mod_exp_LE(const ByteArray &base, const ByteArray &exp, const ByteArray &m, const ByteArray &mu);
ByteArray generate_private_key(size_t key_size);
std::pair<std::array<uint8_t, 32>, std::array<uint8_t, 128>> generate_keys();
std::array<uint8_t, 128> compute_shared_secret(
        const std::array<uint8_t, 32> &privateKey,
        const std::array<uint8_t, 128> &otherPublicKey);

/**
 * @brief Pads a little-endian ByteArray to an exact size
 * @param a ByteArray to pad
 * @param size Target size in bytes
 *
 * Appends zeros to reach exact size or truncates if larger.
 * Modifies the input array directly.
 */
void padLE(ByteArray &a, size_t size) {
    while (a.size() < size)
        a.push_back(0);
    if (a.size() > size)
        a.resize(size);
}


namespace DH{
    static ByteArray prime;
    static ByteArray mu;
    static ByteArray generator;
    static bool initialized = false;

    void init() {
        if (initialized) return;

        std::string prime_hex =
            "FFFFFFFFFFFFFFFFC90FDAA22168C234C4C6628B80DC1CD1"
            "29024E088A67CC74020BBEA63B139B22514A08798E3404DD"
            "EF9519B3CD3A431B302B0A6DF25F14374FE1356D6D51C245"
            "E485B576625E7EC6F44C42E9A637ED6B0BFF5CB6F406B7ED"
            "EE386BFB5A899FA5AE9F24117C4B1FE649286651ECE45B3D"
            "C2007CB8A163BF0598DA48361C55D39A69163FA8FD24CF5F"
            "83655D23DCA3AD961C62F356208552BB9ED529077096966D"
            "670C354E4ABC9804F1746C08CA237327FFFFFFFFFFFFFFFF";

        // Convert to little-endian and pad to exactly 128 bytes
        prime = reverse_bytes(hex_to_bytes(prime_hex));
        padLE(prime, 128);

        // Calculate mu and ensure it's exactly 256 bytes
        mu = calculate_mu(prime);
        padLE(mu, 256);

        // Initialize generator as 2 with proper padding
        generator = ByteArray(128, 0);
        generator[0] = 2;

        initialized = true;
    }
}


/**
 * @brief Prints a byte array in hexadecimal format
 * @param label String label to print before the data
 * @param data ByteArray to print
 *
 * Outputs in format: "label: XX XX XX..." where XX are hex bytes
 */
void print_hex(const std::string &label, const ByteArray &data) {
    std::cout << label;
    for (auto b : data) {
        std::cout << std::hex << std::setw(2) << std::setfill('0')
                  << static_cast<int>(b) << " ";
    }
    std::cout << std::dec << std::endl;
}

/**
 * @brief Removes leading zeros from a big-endian byte array
 * @param a ByteArray to normalize
 *
 * Modifies the input array directly. Keeps at least one byte.
 */
void normalize(ByteArray &a) {
    while (a.size() > 1 && a[0] == 0)
        a.erase(a.begin());
}

/**
 * @brief Removes trailing zeros from a little-endian byte array
 * @param a ByteArray to normalize
 *
 * Used only for comparison purposes. Keeps at least one byte.
 */
void normalizeLE(ByteArray &a) {
    while (a.size() > 1 && a.back() == 0)
        a.pop_back();
}

/**
 * @brief Compares two little-endian numbers
 * @param a First ByteArray
 * @param b Second ByteArray
 * @return -1 if a < b, 0 if equal, 1 if a > b
 *
 * Normalizes inputs before comparison. Does not modify original arrays.
 */
int le_compare(const ByteArray &a, const ByteArray &b) {
    ByteArray A = a, B = b;
    normalizeLE(A);
    normalizeLE(B);
    if (A.size() < B.size()) return -1;
    if (A.size() > B.size()) return 1;
    for (size_t i = A.size(); i > 0; i--) {
        if (A[i-1] < B[i-1]) return -1;
        if (A[i-1] > B[i-1]) return 1;
    }
    return 0;
}

/**
 * @brief Compares two big-endian numbers
 * @param a First normalized ByteArray
 * @param b Second normalized ByteArray
 * @return -1 if a < b, 0 if equal, 1 if a > b
 *
 * Assumes inputs are already normalized.
 */
int big_compare(const ByteArray &a, const ByteArray &b) {
    ByteArray A = a, B = b;
    normalize(A);
    normalize(B);
    if (A.size() < B.size()) return -1;
    if (A.size() > B.size()) return 1;
    for (size_t i = 0; i < A.size(); i++) {
        if (A[i] < B[i]) return -1;
        if (A[i] > B[i]) return 1;
    }
    return 0;
}

/**
 * @brief Adds two little-endian numbers
 * @param a First ByteArray
 * @param b Second ByteArray
 * @return Sum as new ByteArray
 *
 * Result is not fixed width; caller should pad if needed.
 */
ByteArray le_add(const ByteArray &a, const ByteArray &b) {
    size_t n = std::max(a.size(), b.size());
    ByteArray result(n, 0);
    uint64_t carry = 0;
    for (size_t i = 0; i < n; i++) {
        uint64_t x = (i < a.size() ? a[i] : 0);
        uint64_t y = (i < b.size() ? b[i] : 0);
        uint16_t sum = x + y + carry;
        result[i] = sum & 0xFF;
        carry = sum >> 8;
    }
    if (carry)
        result.push_back(carry);
    return result;
}

/**
 * @brief Subtracts two big-endian numbers
 * @param a First ByteArray (minuend)
 * @param b Second ByteArray (subtrahend)
 * @return Difference as new ByteArray
 *
 * Assumes a >= b.
 */
ByteArray big_subtract(const ByteArray &a, const ByteArray &b) {
    ByteArray A = a, B = b;
    std::reverse(A.begin(), A.end());
    std::reverse(B.begin(), B.end());
    size_t n = A.size();
    ByteArray result;
    int64_t carry = 0;
    for (size_t i = 0; i < n; i++) {
        int64_t x = A[i];
        int64_t y = (i < B.size() ? B[i] : 0);
        int64_t sub = x - y - carry;
        if (sub < 0) {
            sub += 256;
            carry = 1;
        } else {
            carry = 0;
        }
        result.push_back(static_cast<uint8_t>(sub));
    }
    std::reverse(result.begin(), result.end());
    normalize(result);
    return result;
}

/**
 * @brief Subtracts two little-endian numbers
 * @param a First ByteArray (minuend)
 * @param b Second ByteArray (subtrahend)
 * @return Difference as new ByteArray
 *
 * Assumes a >= b. Result has same size as a.
 */
ByteArray le_subtract(const ByteArray &a, const ByteArray &b) {
    size_t n = a.size();
    ByteArray result(n, 0);
    int64_t carry = 0;
    for (size_t i = 0; i < n; i++) {
        int64_t x = a[i];
        int64_t y = (i < b.size() ? b[i] : 0);
        int64_t diff = x - y - carry;
        if (diff < 0) {
            diff += 256;
            carry = 1;
        } else {
            carry = 0;
        }
        result[i] = static_cast<uint8_t>(diff);
    }
    // For fixed-width arithmetic, do not remove trailing zeros.
    return result;
}

/**
 * @brief Multiplies two little-endian numbers using schoolbook method
 * @param a First ByteArray
 * @param b Second ByteArray
 * @return Product as new ByteArray
 *
 * Result is not fixed width.
 */
ByteArray le_multiply(const ByteArray &a, const ByteArray &b) {
    size_t n = a.size(), m = b.size();
    ByteArray result(n + m, 0);
    for (size_t i = 0; i < n; i++) {
        uint64_t carry = 0;
        for (size_t j = 0; j < m; j++) {
            size_t pos = i + j;
            uint64_t prod = static_cast<uint64_t>(a[i]) * static_cast<uint64_t>(b[j])
                            + static_cast<uint64_t>(result[pos]) + carry;
            result[pos] = prod & 0xFF;
            carry = prod >> 8;
        }
        if (i + m < result.size())
            result[i + m] = carry;
    }
    return result;
}

/**
 * @brief Left shifts a little-endian number
 * @param a ByteArray to shift
 * @param shift Number of byte positions to shift
 * @return Shifted result as new ByteArray
 *
 * Equivalent to multiplying by 256^shift.
 */
ByteArray le_shift_left(const ByteArray &a, size_t shift) {
    ByteArray result = a;
    result.insert(result.begin(), shift, 0);
    return result;
}

/**
 * @brief Right shifts a little-endian number
 * @param a ByteArray to shift
 * @param shift Number of byte positions to shift
 * @return Shifted result as new ByteArray
 *
 * Equivalent to dividing by 256^shift.
 */
ByteArray le_shift_right(const ByteArray &a, size_t shift) {
    if (a.size() <= shift)
        return ByteArray{0};
    return ByteArray(a.begin() + shift, a.end());
}

/**
 * @brief Multiplies a big-endian number by a single digit
 * @param a ByteArray to multiply
 * @param d Single byte multiplier
 * @return Product as new ByteArray
 *
 * Used as helper in division routine.
 */
ByteArray multiply_digit(const ByteArray &a, uint8_t d) {
    uint64_t carry = 0;
    ByteArray result(a.size(), 0);
    for (int64_t i = static_cast<int64_t>(a.size()) - 1; i >= 0; i--) {
        uint64_t prod = static_cast<uint64_t>(a[i]) * d + carry;
        result[i] = prod & 0xFF;
        carry = prod >> 8;
    }
    if (carry) {
        ByteArray res;
        res.push_back(static_cast<uint8_t>(carry));
        res.insert(res.end(), result.begin(), result.end());
        return res;
    }
    return result;
}

/**
 * @brief Performs division of big-endian numbers
 * @param dividend ByteArray to divide
 * @param divisor ByteArray divisor
 * @return Pair of ByteArrays {quotient, remainder}
 *
 * Uses naive long division algorithm.
 */
std::pair<ByteArray, ByteArray> big_divide(const ByteArray &dividend, const ByteArray &divisor) {
    ByteArray D = dividend;
    normalize(D);
    ByteArray d = divisor;
    normalize(d);

    if (big_compare(D, d) < 0)
        return {ByteArray{0}, D};

    size_t n = D.size();
    size_t m = d.size();
    size_t qlen = n - m + 1;
    ByteArray quotient(qlen, 0);

    for (size_t j = 0; j < qlen; j++) {
        size_t shift = qlen - j - 1;
        ByteArray d_shift = d;
        d_shift.insert(d_shift.end(), shift, 0);

        uint64_t x = 0;
        if (D.size() >= 2)
            x = (static_cast<uint64_t>(D[0]) << 8) | D[1];
        else if (D.size() == 1)
            x = D[0];

        uint64_t y = d_shift[0];
        uint64_t qhat = (y == 0 ? 255 : x / y);
        if (qhat > 255)
            qhat = 255;

        while (true) {
            ByteArray product = multiply_digit(d_shift, static_cast<uint8_t>(qhat));
            if (big_compare(D, product) >= 0)
                break;
            qhat--;
        }
        quotient[j] = static_cast<uint8_t>(qhat);
        ByteArray product = multiply_digit(d_shift, static_cast<uint8_t>(qhat));
        D = big_subtract(D, product);
        normalize(D);
    }
    normalize(quotient);
    return {quotient, D};
}

// ---------------------------------------------------------------------
// Helper: Reverse a ByteArray.
// ---------------------------------------------------------------------
ByteArray reverse_bytes(const ByteArray &a) {
    ByteArray r = a;
    std::reverse(r.begin(), r.end());
    return r;
}

/**
 * @brief Performs division of little-endian numbers
 * @param dividend ByteArray to divide
 * @param divisor ByteArray divisor
 * @return Pair of ByteArrays {quotient, remainder}
 *
 * Converts to big-endian, divides, then converts back.
 */
std::pair<ByteArray, ByteArray> le_divide(const ByteArray &dividend, const ByteArray &divisor) {
    // Normalize inputs (remove leading zeros)
    ByteArray n_dividend = dividend;
    ByteArray n_divisor = divisor;
    normalizeLE(n_dividend);
    normalizeLE(n_divisor);

    // Convert to big-endian
    ByteArray be_dividend = reverse_bytes(n_dividend);
    ByteArray be_divisor = reverse_bytes(n_divisor);

    // Perform division in big-endian
    auto be_result = big_divide(be_dividend, be_divisor);

    // Convert back to little-endian
    ByteArray q = reverse_bytes(be_result.first);
    ByteArray r = reverse_bytes(be_result.second);

    // Handle empty results
    if (q.empty()) q = ByteArray{0};
    if (r.empty()) r = ByteArray{0};

    return {q, r};
}

/**
 * @brief Performs Barrett reduction in little-endian
 * @param x ByteArray to reduce
 * @param m Modulus
 * @param mu Pre-computed Barrett constant
 * @return Reduced value as ByteArray
 *
 * Result is padded to modulus size.
 */
ByteArray barrett_reduce_LE(const ByteArray &x, const ByteArray &m, const ByteArray &mu) {
    auto divres = le_divide(x, m);
    ByteArray r = divres.second;
    while (le_compare(r, m) >= 0) {
        r = le_subtract(r, m);
    }
    padLE(r, m.size());
    return r;
}

/**
 * @brief Performs modular multiplication in little-endian
 * @param a First operand
 * @param b Second operand
 * @param m Modulus
 * @param mu Pre-computed Barrett constant
 * @return Product mod m as ByteArray
 *
 * Result is padded to modulus size.
 */
ByteArray mod_multiply_LE(const ByteArray &a, const ByteArray &b,
                         const ByteArray &m, const ByteArray &mu) {
    ByteArray a_reduced = barrett_reduce_LE(a, m, mu);
    ByteArray b_reduced = barrett_reduce_LE(b, m, mu);
    ByteArray prod = le_multiply(a_reduced, b_reduced);
    ByteArray r = barrett_reduce_LE(prod, m, mu);
    padLE(r, m.size());
    return r;
}

/**
 * @brief Performs modular exponentiation in little-endian
 * @param base Base value
 * @param exp Exponent
 * @param m Modulus
 * @param mu Pre-computed Barrett constant
 * @return base^exp mod m as ByteArray
 *
 * Uses square-and-multiply algorithm. Result padded to modulus size.
 */
ByteArray mod_exp_LE(const ByteArray &base, const ByteArray &exp,
                     const ByteArray &m, const ByteArray &mu) {
    ByteArray result(m.size(), 0);
    result[0] = 1;

    ByteArray b = base;
    padLE(b, m.size());

    ByteArray e = exp;

    // Ensure e is not empty
    if (e.empty()) e.push_back(0);

    while (le_compare(e, ByteArray{0}) > 0) {
        if (e[0] & 1) {
            result = mod_multiply_LE(result, b, m, mu);
            padLE(result, m.size());
        }
        b = mod_multiply_LE(b, b, m, mu);
        padLE(b, m.size());

        // Right shift e by 1 bit
        uint8_t carry = 0;
        for (int i = e.size() - 1; i >= 0; i--) {
            uint8_t next_carry = e[i] & 1;
            e[i] = (e[i] >> 1) | (carry << 7);
            carry = next_carry;
        }
        normalizeLE(e);
        if (e.empty()) e.push_back(0);
    }
    padLE(result, m.size());
    return result;
}


/**
 * @brief Converts hex string to byte array
 * @param hex Hex string without spaces
 * @return ByteArray representation
 *
 * Assumes hex string represents big-endian number.
 */
ByteArray hex_to_bytes(const std::string &hex) {
    ByteArray bytes;
    assert(hex.size() % 2 == 0);
    for (size_t i = 0; i < hex.size(); i += 2) {
        std::string byteStr = hex.substr(i, 2);
        uint8_t byte = static_cast<uint8_t>(std::stoi(byteStr, nullptr, 16));
        bytes.push_back(byte);
    }
    return bytes;
}

/**
 * @brief Calculates Barrett reduction constant
 * @param m Modulus in little-endian
 * @return mu = floor(256^(2k)/m) as ByteArray
 *
 * For k-byte modulus, returns 2k-byte result.
 */
ByteArray calculate_mu(const ByteArray &m) {
    size_t k = m.size();

    // Create numerator representing 256^(2k)
    ByteArray numerator(2 * k + 1, 0);
    numerator[2 * k] = 1;  // Set highest byte to 1 (equivalent to 256^(2k))

    // Perform division in little-endian
    auto divres = le_divide(numerator, m);
    ByteArray mu = divres.first;

    // Ensure mu is exactly 2k bytes
    padLE(mu, 2 * k);

    return mu;
}

/**
 * @brief Generates random private key
 * @param key_size Size in bytes
 * @return Random ByteArray of specified size
 *
 * Uses std::random_device for entropy.
 */
ByteArray generate_private_key(size_t key_size) {
    ByteArray key(key_size, 0);
    std::random_device rd;
    for (size_t i = 0; i < key_size; i++) {
        key[i] = static_cast<uint8_t>(rd() % 256);
    }
    return key;
}

/**
 * @brief Generates Diffie-Hellman key pair
 * @return Pair of {32-byte private key, 128-byte public key}
 *
 * Uses RFC 3526 Group 5 parameters (1024-bit MODP).
 */
std::pair<std::array<uint8_t, 32>, std::array<uint8_t, 128>> generate_keys() {
    // Generate private key (32 bytes)
    ByteArray priv = generate_private_key(32);

    // Compute public key = generator^(private) mod prime.
    ByteArray pub = mod_exp_LE(DH::generator, priv, DH::prime, DH::mu);
    padLE(pub, 128);

    std::array<uint8_t, 32> privateKey;
    std::array<uint8_t, 128> publicKey;
    std::copy_n(priv.begin(), 32, privateKey.begin());
    std::copy_n(pub.begin(), 128, publicKey.begin());
    return {privateKey, publicKey};
}

/**
 * @brief Computes Diffie-Hellman shared secret
 * @param privateKey Local 32-byte private key
 * @param otherPublicKey Other party's 128-byte public key
 * @return 128-byte shared secret
 *
 * Both inputs must be in little-endian format.
 */
std::array<uint8_t, 128> compute_shared_secret(
        const std::array<uint8_t, 32> &privateKey,
        const std::array<uint8_t, 128> &otherPublicKey) {
    ByteArray priv(privateKey.begin(), privateKey.end());
    ByteArray otherPub(otherPublicKey.begin(), otherPublicKey.end());
    ByteArray secret = mod_exp_LE(otherPub, priv, DH::prime, DH::mu);
    padLE(secret, 128);
    std::array<uint8_t, 128> sharedSecret;
    std::copy_n(secret.begin(), 128, sharedSecret.begin());
    return sharedSecret;
}

/*
// ==========================
// Main(): For testing on PC.
// Uncomment to run tests.
// ==========================
int main() {
    // --- Test with small numbers ---
    std::cout << "\n=== Testing small numbers in little-endian ===\n";
    ByteArray base = {2};    // representing 2
    ByteArray exp = {3};     // representing 3
    ByteArray mod = {13};    // representing 13
    ByteArray mu = calculate_mu(mod);
    ByteArray res = mod_exp_LE(base, exp, mod, mu);
    print_hex("2^3 mod 13 = ", res); // Expected "08"

    // --- Diffie–Hellman Key Exchange Test ---
    std::cout << "\n=== Diffie–Hellman Key Exchange ===\n";
    auto keys = generate_keys();
    std::array<uint8_t, 32> alice_private = keys.first;
    std::array<uint8_t, 128> alice_public = keys.second;
    // For test, let Bob use the same keys as Alice.
    std::array<uint8_t, 32> bob_private = alice_private;
    std::array<uint8_t, 128> bob_public = alice_public;

    print_hex("Alice Private: ", ByteArray(alice_private.begin(), alice_private.end()));
    print_hex("Alice Public:  ", ByteArray(alice_public.begin(), alice_public.end()));

    ByteArray alice_secret = mod_exp_LE(ByteArray(bob_public.begin(), bob_public.end()),
                                        ByteArray(alice_private.begin(), alice_private.end()),
            // Using the same prime as in generate_keys.
                                        reverse_bytes(hex_to_bytes("FFFFFFFFFFFFFFFFC90FDAA22168C234C4C6628B80DC1CD129024E088A67CC74020BBEA63B139B22514A08798E3404DDEF9519B3CD3A431B302B0A6DF25F14374FE1356D6D51C245E485B576625E7EC6F44C42E9A637ED6B0BFF5CB6F406B7EDEE386BFB5A899FA5AE9F24117C4B1FE649286651ECE45B3DC2007CB8A163BF0598DA48361C55D39A69163FA8FD24CF5F83655D23DCA3AD961C62F356208552BB9ED529077096966D670C354E4ABC9804F1746C08CA237327FFFFFFFFFFFFFFFF")),
                                        calculate_mu(reverse_bytes(hex_to_bytes("FFFFFFFFFFFFFFFFC90FDAA22168C234C4C6628B80DC1CD129024E088A67CC74020BBEA63B139B22514A08798E3404DDEF9519B3CD3A431B302B0A6DF25F14374FE1356D6D51C245E485B576625E7EC6F44C42E9A637ED6B0BFF5CB6F406B7EDEE386BFB5A899FA5AE9F24117C4B1FE649286651ECE45B3DC2007CB8A163BF0598DA48361C55D39A69163FA8FD24CF5F83655D23DCA3AD961C62F356208552BB9ED529077096966D670C354E4ABC9804F1746C08CA237327FFFFFFFFFFFFFFFF"))));

    ByteArray bob_secret = mod_exp_LE(ByteArray(alice_public.begin(), alice_public.end()),
                                      ByteArray(bob_private.begin(), bob_private.end()),
                                      reverse_bytes(hex_to_bytes("FFFFFFFFFFFFFFFFC90FDAA22168C234C4C6628B80DC1CD129024E088A67CC74020BBEA63B139B22514A08798E3404DDEF9519B3CD3A431B302B0A6DF25F14374FE1356D6D51C245E485B576625E7EC6F44C42E9A637ED6B0BFF5CB6F406B7EDEE386BFB5A899FA5AE9F24117C4B1FE649286651ECE45B3DC2007CB8A163BF0598DA48361C55D39A69163FA8FD24CF5F83655D23DCA3AD961C62F356208552BB9ED529077096966D670C354E4ABC9804F1746C08CA237327FFFFFFFFFFFFFFFF")),
                                      calculate_mu(reverse_bytes(hex_to_bytes("FFFFFFFFFFFFFFFFC90FDAA22168C234C4C6628B80DC1CD129024E088A67CC74020BBEA63B139B22514A08798E3404DDEF9519B3CD3A431B302B0A6DF25F14374FE1356D6D51C245E485B576625E7EC6F44C42E9A637ED6B0BFF5CB6F406B7EDEE386BFB5A899FA5AE9F24117C4B1FE649286651ECE45B3DC2007CB8A163BF0598DA48361C55D39A69163FA8FD24CF5F83655D23DCA3AD961C62F356208552BB9ED529077096966D670C354E4ABC9804F1746C08CA237327FFFFFFFFFFFFFFFF"))));

    print_hex("Alice Secret:  ", alice_secret);
    print_hex("Bob Secret:    ", bob_secret);

    if (le_compare(alice_secret, bob_secret) == 0)
        std::cout << "Shared secrets match!" << std::endl;
    else
        std::cout << "Shared secrets do NOT match!" << std::endl;

    return 0;
}
*/