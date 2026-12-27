#include "Vtt_um_lucasew0_braavos_v02.h"
#include "verilated.h"
#include <cstdint>
#include <cstring>

struct DutCtx {
    VerilatedContext* contextp;
    Vtt_um_lucasew0_braavos_v02* top;
    uint64_t cycles;
    uint64_t contention_cycles;
    uint64_t od_violation_cycles;
};

static inline void eval_wire_bus(Vtt_um_lucasew0_braavos_v02* top,
                                 uint8_t uio_ext_low,
                                 uint8_t uio_ext_oe,
                                 uint8_t uio_ext_val) {
    // Exact bus equation matching v02/test/tb_v02.v:
    //   chip_drv = (uio_oe & uio_out) | ~uio_oe
    //   ext_drv  = (uio_ext_oe & uio_ext_val) | (~uio_ext_oe & ~uio_ext_low)
    //   uio_in   = chip_drv & ext_drv
    uint8_t oe = top->uio_oe & 0xFF;
    uint8_t out = top->uio_out & 0xFF;
    uint8_t chip_drv = (oe & out) | (~oe & 0xFF);
    uint8_t ext_drv  = (uio_ext_oe & uio_ext_val) | ((~uio_ext_oe & 0xFF) & (~uio_ext_low & 0xFF));
    top->uio_in = chip_drv & ext_drv;
}

extern "C" {

void* dut_create() {
    auto* c = new DutCtx();
    c->contextp = new VerilatedContext();
    c->top = new Vtt_um_lucasew0_braavos_v02(c->contextp);
    c->cycles = 0;
    c->contention_cycles = 0;
    c->od_violation_cycles = 0;
    c->top->ena = 1;
    c->top->clk = 0;
    c->top->rst_n = 0;
    c->top->ui_in = 0x40; // CSN=1
    c->top->uio_in = 0xFF;
    c->top->eval();
    return c;
}

void dut_destroy(void* handle) {
    auto* c = static_cast<DutCtx*>(handle);
    if (!c) return;
    delete c->top;
    delete c->contextp;
    delete c;
}

void dut_reset(void* handle, int cycles) {
    auto* c = static_cast<DutCtx*>(handle);
    c->cycles = 0;
    c->contention_cycles = 0;
    c->od_violation_cycles = 0;
    c->top->ena = 1;
    c->top->ui_in = 0x40; // CSN=1, SCK=0, MOSI=0
    c->top->rst_n = 0;
    for (int i = 0; i < cycles; ++i) {
        c->top->clk = 0;
        eval_wire_bus(c->top, 0, 0, 0);
        c->top->eval();
        c->top->clk = 1;
        eval_wire_bus(c->top, 0, 0, 0);
        c->top->eval();
    }
    c->top->rst_n = 1;
    for (int i = 0; i < 6; ++i) {
        c->top->clk = 0;
        eval_wire_bus(c->top, 0, 0, 0);
        c->top->eval();
        c->top->clk = 1;
        eval_wire_bus(c->top, 0, 0, 0);
        c->top->eval();
    }
}

uint32_t dut_step(void* handle,
                  uint8_t ui_in,
                  uint8_t uio_ext_low,
                  uint8_t uio_ext_oe,
                  uint8_t uio_ext_val) {
    auto* c = static_cast<DutCtx*>(handle);
    auto* top = c->top;
    top->ui_in = ui_in;

    // Half-cycle LOW
    top->clk = 0;
    eval_wire_bus(top, uio_ext_low, uio_ext_oe, uio_ext_val);
    top->eval();
    eval_wire_bus(top, uio_ext_low, uio_ext_oe, uio_ext_val);
    top->eval();

    // Rising edge
    top->clk = 1;
    top->eval();
    eval_wire_bus(top, uio_ext_low, uio_ext_oe, uio_ext_val);
    top->eval();

    c->cycles++;
    uint8_t oe  = top->uio_oe & 0xFF;
    uint8_t out = top->uio_out & 0xFF;
    uint8_t in  = top->uio_in & 0xFF;
    uint8_t uo  = top->uo_out & 0xFF;
    if (oe & uio_ext_oe) c->contention_cycles++;
    if ((oe & out) & 0x03) c->od_violation_cycles++;

    return (uint32_t(uo) << 24) | (uint32_t(oe) << 16) | (uint32_t(out) << 8) | uint32_t(in);
}

uint32_t dut_step_n(void* handle,
                    int n,
                    uint8_t ui_in,
                    uint8_t uio_ext_low,
                    uint8_t uio_ext_oe,
                    uint8_t uio_ext_val) {
    uint32_t last = 0;
    for (int i = 0; i < n; ++i) {
        last = dut_step(handle, ui_in, uio_ext_low, uio_ext_oe, uio_ext_val);
    }
    return last;
}

void dut_spi_xfer(void* handle,
                  const uint8_t* tx,
                  uint8_t* rx,
                  int nbytes,
                  int half,
                  uint8_t uio_ext_low,
                  uint8_t uio_ext_oe,
                  uint8_t uio_ext_val) {
    // SCK=bit7, CSN=bit6, MOSI=bit5, MISO=uo_out[7]
    uint8_t ui = 0x40; // CSN=1
    ui &= ~(1 << 6);   // CSN=0
    dut_step_n(handle, half, ui, uio_ext_low, uio_ext_oe, uio_ext_val);
    for (int b = 0; b < nbytes; ++b) {
        uint8_t byte = tx[b];
        uint8_t r = 0;
        for (int i = 7; i >= 0; --i) {
            if ((byte >> i) & 1) ui |= (1 << 5);
            else                 ui &= ~(1 << 5);
            uint32_t obs = dut_step_n(handle, half, ui, uio_ext_low, uio_ext_oe, uio_ext_val);
            uint8_t uo = (obs >> 24) & 0xFF;
            r = (r << 1) | ((uo >> 7) & 1);
            ui |= (1 << 7); // SCK=1
            dut_step_n(handle, half, ui, uio_ext_low, uio_ext_oe, uio_ext_val);
            ui &= ~(1 << 7); // SCK=0
        }
        rx[b] = r;
    }
    dut_step_n(handle, half, ui, uio_ext_low, uio_ext_oe, uio_ext_val);
    ui |= (1 << 6); // CSN=1
    dut_step_n(handle, half, ui, uio_ext_low, uio_ext_oe, uio_ext_val);
}

uint64_t dut_get_cycles(void* handle) {
    return static_cast<DutCtx*>(handle)->cycles;
}

uint64_t dut_get_contention(void* handle) {
    return static_cast<DutCtx*>(handle)->contention_cycles;
}

} // extern "C"
