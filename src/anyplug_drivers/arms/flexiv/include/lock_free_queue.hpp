/**
 * @file lock_free_queue.hpp
 * @brief 通用无锁队列，用于单生产者单消费者（SPSC）场景
 * @author Yakun Ma
 * @date February 3, 2026
 */

#ifndef LOCK_FREE_QUEUE_HPP
#define LOCK_FREE_QUEUE_HPP

#include <cmath>
#include <cstring>
#include <algorithm>

/**
 * @brief 单生产者单消费者无锁环形队列
 * 
 * 核心特性：
 * - 使用内存屏障 (__sync_synchronize) 保证线程间可见性
 * - 队列大小自动向上取整到2的幂次
 * - 使用位掩码优化取模运算：(index & mask) vs (index % size)
 * - 支持任意数据类型的字节流传输
 * 
 * 适用场景：
 * - 生产者：非实时线程（低频写入）
 * - 消费者：实时线程（高频读取，如1kHz控制循环）
 */
class LockFreeQueue {
public:
    LockFreeQueue() 
        : m_tail(0)
        , m_head(0)
        , m_mask(0)
        , m_data(nullptr)
        , m_initialized(false)
    {}

    virtual ~LockFreeQueue() {
        if (m_data != nullptr) {
            delete[] m_data;
            m_data = nullptr;
        }
    }

    void reset() {
        m_head = 0;
        m_tail = 0;
    }

    /**
     * @brief 初始化队列
     * @param size 队列大小（字节数，将自动向上取整到2的幂次）
     * @return true=成功, false=失败
     */
    bool init(unsigned long size) {
        size = roundUpToPowerOfTwo(size);
        m_head = 0;
        m_tail = 0;

        if (size < 2) {
            m_data = nullptr;
            m_mask = 0;
            return false;
        }

        if (m_data != nullptr) {
            delete[] m_data;
            m_data = nullptr;
        }

        m_data = new unsigned char[size];

        if (m_data == nullptr) {
            m_mask = 0;
            return false;
        }

        m_mask = size - 1;
        m_initialized = true;

        return true;
    }

    bool initialized() const { 
        return m_initialized; 
    }

    /**
     * @brief 将数据推入队列（生产者调用）
     * @param src 源数据指针
     * @param writeLength 写入长度（字节）
     * @return 实际写入的字节数（0表示队列满）
     */
    unsigned long push(const unsigned char* src, unsigned long writeLength) {
        if (src == nullptr) {
            return 0;
        }

        // 获取队列剩余空间
        unsigned long unusedLength = unused();

        // 空间不足则拒绝写入（避免数据不完整）
        if (writeLength > unusedLength) {
            return 0;
        }

        __sync_synchronize();

        unsigned long lengthAfterTail = std::min(writeLength, m_mask + 1 - (m_tail & m_mask));

        // 将数据从 m_tail 写到队列尾部
        std::memcpy(m_data + (m_tail & m_mask), src, lengthAfterTail);

        // 如果有剩余数据，从队列头部继续写（环绕）
        std::memcpy(m_data, src + lengthAfterTail, writeLength - lengthAfterTail);

        // 确保数据写入完成后再更新 m_tail
        __sync_synchronize();

        m_tail = m_tail + writeLength;

        return writeLength;
    }

    /**
     * @brief 从队列读取数据并更新读指针（消费者调用）
     * @param dst 目标缓冲区
     * @param readLength 期望读取长度（字节）
     * @return 实际读取的字节数
     */
    unsigned long pop(unsigned char* dst, unsigned long readLength) {
        readLength = peek(dst, readLength);
        m_head = m_head + readLength;
        return readLength;
    }

    /**
     * @brief 从队列读取数据但不更新读指针（消费者调用）
     * @param dst 目标缓冲区
     * @param readLength 期望读取长度（字节）
     * @return 实际读取的字节数
     */
    unsigned long peek(unsigned char* dst, unsigned long readLength) const {
        if (dst == nullptr) {
            return 0;
        }

        // 获取队列中可读数据量
        unsigned long dataLength = size();

        if (readLength > dataLength) {
            readLength = dataLength;
        }

        __sync_synchronize();

        unsigned long lengthAfterHead = std::min(readLength, m_mask + 1 - (m_head & m_mask));

        // 从 m_head 读到队列尾部
        std::memcpy(dst, m_data + (m_head & m_mask), lengthAfterHead);

        // 如果有剩余，从队列头部继续读（环绕）
        std::memcpy(dst + lengthAfterHead, m_data, readLength - lengthAfterHead);

        // 确保数据读取完成后再返回
        __sync_synchronize();

        return readLength;
    }

    // 获取队列中的数据量（字节）
    unsigned long size() const { 
        return m_tail - m_head; 
    }

    // 检查队列是否已满
    bool full() const { 
        return m_tail - m_head > m_mask; 
    }

    bool empty() const { 
        return m_tail == m_head; 
    }

    // 获取队列剩余空间（字节）
    unsigned long unused() const { 
        return (m_mask + 1) - (m_tail - m_head); 
    }

protected:
    // 检查是否是2的幂次
    bool isPowerOfTwo(unsigned long size) const {
        return (size != 0 && (size & (size - 1)) == 0);
    }

    // 向上取整到最近的2的幂次
    unsigned long roundUpToPowerOfTwo(unsigned long size) {
        if (isPowerOfTwo(size)) {
            return size;
        }

        // 2^n = x ---> n = log(x)/log(2)
        unsigned long n = std::ceil(std::log(static_cast<double>(size)) / std::log(2.0));

        return static_cast<unsigned long>(std::pow(2.0, n));
    }

    // tail指针：数据写入位置
    unsigned long m_tail;

    // head指针：数据读取位置
    unsigned long m_head;

    // 掩码 = 队列大小 - 1（用于快速取模）
    unsigned long m_mask;

    // 数据缓冲区起始地址
    unsigned char* m_data;

    bool m_initialized;
};

#endif // LOCK_FREE_QUEUE_HPP

