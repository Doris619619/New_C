#pragma once

#include <vector>
#include <cstdint>
#include <cstring>
#include <stdexcept>

namespace rm_serial
{

class RingBuffer
{
public:
  explicit RingBuffer(size_t capacity = 1024)
  : buffer_(capacity), head_(0), tail_(0), full_(false) {}

  size_t size() const;

  void push(const uint8_t* data, size_t len);
  int find(uint8_t value) const;
  bool peek(size_t index, uint8_t& out) const;
  bool read(size_t index, uint8_t* out, size_t len) const;
  void drop(size_t len);
  void clear();

private:
  std::vector<uint8_t> buffer_;
  size_t head_;
  size_t tail_;
  bool full_;

  size_t capacity() const { return buffer_.size(); }
  size_t advance(size_t pos, size_t count) const;
};

} // namespace rm_serial
