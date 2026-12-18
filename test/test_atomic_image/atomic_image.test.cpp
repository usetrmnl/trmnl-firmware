#include <atomic_image.h>
#include <string>
#include <unity.h>

struct FakeFs {
  std::string saved = "old", tmp;
  bool shortWrite = false, truncate = false, corrupt = false, failRename = false;
  size_t offset = 0;
  struct File {
    FakeFs &fs;
    operator bool() const { return true; }
    size_t size() const { return fs.tmp.size(); }
    size_t write(const uint8_t *data, size_t n) {
      if (fs.shortWrite) --n;
      fs.tmp.append(reinterpret_cast<const char *>(data), n);
      return n;
    }
    size_t read(uint8_t *data, size_t n) {
      if (fs.truncate) --n;
      memcpy(data, fs.tmp.data() + fs.offset, n);
      if (fs.corrupt) data[0] ^= 1;
      fs.offset += n;
      return n;
    }
    void close() {}
  };
  File open(const char *, const char *mode, bool = false) {
    if (*mode == 'w') tmp.clear();
    offset = 0;
    return {*this};
  }
  bool rename(const char *, const char *) {
    if (failRename) return false;
    saved = tmp;
    tmp.clear();
    return true;
  }
  void remove(const char *) { tmp.clear(); }
};

void test_commit_only_verified_image() {
  std::string bytes(5107, 'a');
  for (int fault = 0; fault <= 4; fault++) {
    FakeFs fs;
    fs.shortWrite = fault == 1;
    fs.truncate = fault == 2;
    fs.corrupt = fault == 3;
    fs.failRename = fault == 4;
    bool ok = image_cache::replace(fs, "/new.png", reinterpret_cast<const uint8_t *>(bytes.data()), bytes.size());
    TEST_ASSERT_EQUAL(fault == 0, ok);
    TEST_ASSERT_TRUE(fs.tmp.empty());
    TEST_ASSERT_TRUE(fs.saved == (fault ? "old" : bytes));
  }
}

void setUp() {}
void tearDown() {}
int main() {
  UNITY_BEGIN();
  RUN_TEST(test_commit_only_verified_image);
  return UNITY_END();
}
