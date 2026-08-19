/**
 * @file Encryption.h
 * @brief Encryption utilities for secure mesh network communication
 *
 * Provides AES-256 encryption/decryption, data conversion utilities,
 * and key derivation functions for secure node communication.
 */

#include <Crypto.h>
#include <AES.h>
#include <string.h>
#include <SHA256.h>

/// Length of ECC public/private keys in bytes (256-bit key length)
/// @note Key length will be 128 when using 1024-bit DH keys (32 for ECC)
#define KEY_LENGTH 32
/// AES-256 key size in bytes
#define AES_KEY_SIZE 32
/// AES block size in bytes (fixed for all AES variants)
#define AES_BLOCK_SIZE 16

/**
 * @brief Encrypts data using AES-256 cipher
 * @param key 32-byte encryption key
 * @param data Input data block (16 bytes)
 * @param encryptedData Output buffer for encrypted data (16 bytes)
 */
void encryptData(const uint8_t *key, const uint8_t *data, uint8_t *encryptedData)
{
    AES256 aesEncryptor;
    aesEncryptor.setKey(key, AES_KEY_SIZE);
    aesEncryptor.encryptBlock(encryptedData, data);
}

/**
 * @brief Decrypts data using AES-256 cipher
 * @param key 32-byte decryption key
 * @param encryptedData Input encrypted data block (16 bytes)
 * @param decryptedData Output buffer for decrypted data (16 bytes)
 */
void decryptData(const uint8_t *key, const uint8_t *encryptedData, uint8_t *decryptedData)
{
    AES256 aesDecryptor;
    aesDecryptor.setKey(key, AES_KEY_SIZE);
    aesDecryptor.decryptBlock(decryptedData, encryptedData);
}

/**
 * @brief Converts float value to byte array
 * @param value Float value to convert
 * @param bytes Output buffer for byte representation (4 bytes)
 */
void floatToBytes(float value, uint8_t *bytes)
{
    memcpy(bytes, &value, sizeof(value));
}

/**
 * @brief Converts byte array back to float value
 * @param bytes Input byte array (4 bytes)
 * @return Float value reconstructed from bytes
 */
float bytesToFloat(const uint8_t *bytes)
{
    float value;
    memcpy(&value, bytes, sizeof(value));
    return value;
}

/**
 * @brief Key Derivation Function using SHA-256
 * @param long_key Input key array (KEY_LENGTH bytes)
 * @return 32-byte array containing derived key
 *
 * Shortens a longer key to a 32-byte key suitable for AES-256
 * using SHA-256 hashing.
 */
std::array<uint8_t, 32> KDF(const std::array<uint8_t, KEY_LENGTH> &long_key)
{
    SHA256 hasher;
    hasher.reset();
    hasher.update(long_key.data(), long_key.size());
    uint8_t hash[32];
    hasher.finalize(hash, sizeof(hash));
    std::array<uint8_t, 32> short_key;
    std::copy(hash, hash + 32, short_key.begin());
    return short_key;
}
