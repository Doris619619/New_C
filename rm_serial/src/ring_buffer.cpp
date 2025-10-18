#include "rm_serial/ring_buffer.hpp"

namespace rm_serial
{

size_t RingBuffer::size() const
{
  if (full_) return capacity();
  if (tail_ >= head_) return tail_ - head_;
  return capacity() - head_ + tail_;
}

void RingBuffer::push(const uint8_t* data, size_t len)
{
  for (size_t i = 0; i < len; ++i)
  {
    buffer_[tail_] = data[i];
    tail_ = (tail_ + 1) % capacity();

    if (full_)
      head_ = (head_ + 1) % capacity();
    else if (tail_ == head_)
      full_ = true;
  }
}

int RingBuffer::find(uint8_t value) const
{
  size_t s = size();
  for (size_t i = 0; i < s; ++i)
  {
    size_t idx = (head_ + i) % capacity();
    if (buffer_[idx] == value)
      return static_cast<int>(i);  // 返回偏移量
  }
  return -1;
}

bool RingBuffer::peek(size_t index, uint8_t& out) const
{
  if (index >= size()) return false;
  out = buffer_[(head_ + index) % capacity()];
  return true;
}

bool RingBuffer::read(size_t index, uint8_t* out, size_t len) const
{
  if (index + len > size()) return false;
  for (size_t i = 0; i < len; ++i)
    out[i] = buffer_[(head_ + index + i) % capacity()];
  return true;
}

void RingBuffer::drop(size_t len)
{
  if (len >= size())
  {
    head_ = tail_;
    full_ = false;
    return;
  }
  head_ = (head_ + len) % capacity();
  full_ = false;
}

void RingBuffer::clear()
{
  head_ = tail_ = 0;
  full_ = false;
}

} // namespace rm_serial

