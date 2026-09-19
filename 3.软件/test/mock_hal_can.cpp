// mock_hal_can.cpp —— mock 后端实现(见 mock_hal_can.h 头注释)
#include <string.h>
#include "mock_hal_can.h"

namespace {

int32_t m_init(HalCan* h)
{
    (void)h;
    return 0;
}

int32_t m_send(HalCan* h, const CanFrame* f)
{
    MockCan* m = (MockCan*)h;
    if (m->send_fail_after == 0) { ++m->err_cnt; return -1; }
    if (m->send_fail_after > 0) --m->send_fail_after;
    if (m->tx_n < 64) m->tx_log[m->tx_n++] = *f;
    return 0;
}

int32_t m_recv(HalCan* h, CanFrame* out)
{
    MockCan* m = (MockCan*)h;
    if (m->rx_n == 0) return 0;
    *out = m->rx_q[m->rx_h];
    m->rx_h = (uint8_t)((m->rx_h + 1) % 64);
    --m->rx_n;
    return 1;
}

void m_flush(HalCan* h)
{
    MockCan* m = (MockCan*)h;
    m->rx_n = 0;
    m->rx_h = 0;
}

uint32_t m_err(HalCan* h)
{
    return ((MockCan*)h)->err_cnt;
}

}  // namespace

void mock_init(MockCan* m)
{
    memset(m, 0, sizeof(MockCan));
    m->hal.init = m_init;
    m->hal.send = m_send;
    m->hal.recv = m_recv;
    m->hal.flush = m_flush;
    m->hal.err_count = m_err;
    m->hal.ctx = m;
    m->send_fail_after = -1;
}

void mock_push(MockCan* m, uint32_t ext_id, uint8_t dlc, const uint8_t* data)
{
    if (m->rx_n >= 64) return;
    uint8_t i = (uint8_t)((m->rx_h + m->rx_n) % 64);
    m->rx_q[i].ext_id = ext_id;
    m->rx_q[i].dlc = dlc;
    for (uint8_t k = 0; k < dlc && k < 8; ++k) m->rx_q[i].data[k] = data[k];
    ++m->rx_n;
}

void mock_push_status(MockCan* m, uint16_t addr, uint8_t func, uint8_t status)
{
    uint8_t d[3];
    d[0] = func;
    d[1] = status;
    d[2] = 0x6B;
    mock_push(m, (uint32_t)addr << 8, 3, d);
}

void mock_tick(MockCan* m, uint32_t ms)
{
    m->now_ms += ms;
}

void mock_clear(MockCan* m)
{
    m->tx_n = 0;
    m->rx_n = 0;
    m->rx_h = 0;
}

const CanFrame* mock_tx_at(const MockCan* m, uint8_t i)
{
    if (i >= m->tx_n) return 0;
    return &m->tx_log[i];
}

uint8_t mock_tx_count(const MockCan* m)
{
    return m->tx_n;
}

uint8_t mock_rx_count(const MockCan* m)
{
    return m->rx_n;
}
