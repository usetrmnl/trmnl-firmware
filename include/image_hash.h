#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace image_hash {
  // LittleFS names on supported boards are limited to 64 bytes. Encode all 256 bits as
  // unpadded base64url, reserving a namespace longer than any conventional cache key.
  constexpr size_t PATH_SIZE = 56; // "/sha256-" + 43 characters + ".png" + NUL

  inline void encode(const uint8_t *digest, char (&path)[PATH_SIZE]) {
    static const char alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
    strcpy(path, "/sha256-");
    char *out = path + 8;
    uint32_t bits = 0;
    int count = 0;
    for (int i = 0; i < 32; ++i) {
      bits = (bits << 8) | digest[i];
      count += 8;
      while (count >= 6) {
        count -= 6;
        *out++ = alphabet[(bits >> count) & 63];
      }
    }
    *out++ = alphabet[(bits << (6 - count)) & 63];
    strcpy(out, ".png");
  }

  inline int nibble(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
  }

  inline bool makePath(const char *name, char (&path)[PATH_SIZE]) {
    if (!name || strlen(name) != 68 || strcmp(name + 64, ".png")) return false;
    uint8_t digest[32];
    for (int i = 0; i < 32; ++i) {
      int hi = nibble(name[i * 2]), lo = nibble(name[i * 2 + 1]);
      if (hi < 0 || lo < 0) return false;
      digest[i] = uint8_t((hi << 4) | lo);
    }
    encode(digest, path);
    return true;
  }

  inline bool isPath(const char *path) {
    return path && strlen(path) == PATH_SIZE - 1 && !strncmp(path, "/sha256-", 8) && !strcmp(path + 51, ".png") &&
           strspn(path + 8, "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_") == 43;
  }

  template <typename Sha256> bool verify(const char *path, const uint8_t *data, size_t size, Sha256 sha256) {
    if (!isPath(path)) return true;
    static const uint8_t signature[] = {137, 'P', 'N', 'G', 13, 10, 26, 10};
    if (!data || size < sizeof(signature) || memcmp(data, signature, sizeof(signature))) return false;
    uint8_t digest[32];
    if (sha256(data, size, digest, 0) != 0) return false; // SHA-256 (not SHA-224)
    char actual[PATH_SIZE];
    encode(digest, actual);
    return !strcmp(actual, path);
  }
} // namespace image_hash
