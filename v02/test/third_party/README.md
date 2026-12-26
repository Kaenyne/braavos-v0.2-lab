# Third-Party Open-Source Verilog Protocol IP (Interoperability Verification)

This directory contains unmodified third-party MIT-licensed Verilog protocol IP cores vendored exclusively for simulation-time interoperability verification against `tt_um_lucasew0_braavos_v02` (`v02/test/tb_v02_interop.v` and `v02/test/test_v02_interop.py`). None of these files are synthesized into BRAAVOS silicon (`v02/rtl/` and `src/` remain unchanged).

All vendored Verilog sources are preserved byte-for-byte from their upstream Git commits, including original copyright and license headers. Complete upstream license texts are stored in `v02/test/third_party/LICENSES/`.

## Vendored Cores

| Core | Upstream Repository | Commit SHA | Commit Date | Author | License | Vendored Files |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `verilog-uart` | `https://github.com/alexforencich/verilog-uart` | `1b867e53af738e4a8bc7c839ca2f1c07f40382dc` | 2025-02-27 | Alex Forencich | MIT (`LICENSES/verilog-uart.LICENSE`) | `verilog-uart/uart.v`, `verilog-uart/uart_tx.v`, `verilog-uart/uart_rx.v` |
| `verilog-i2c` | `https://github.com/alexforencich/verilog-i2c` | `a65be4045e898a52e791c6ee71f8f79a7cd2e129` | 2025-02-27 | Alex Forencich | MIT (`LICENSES/verilog-i2c.LICENSE`) | `verilog-i2c/i2c_master.v`, `verilog-i2c/i2c_slave.v` |
| `verilog-ethernet` | `https://github.com/alexforencich/verilog-ethernet` | `77320a9471d19c7dd383914bc049e02d9f4f1ffb` | 2025-02-27 | Alex Forencich | MIT (`LICENSES/verilog-ethernet.LICENSE`) | `verilog-ethernet/lfsr.v`, `verilog-ethernet/axis_gmii_rx.v` |
| `spi-master` | `https://github.com/nandland/spi-master` | `1ab581969f8ea2f794072a144b55cd74e5a54f34` | 2022-01-31 | Russell Merrick (Nandland) | MIT (`LICENSES/spi-master.LICENSE`) | `spi-master/SPI_Master.v`, `spi-master/SPI_Master_With_Single_CS.v` |

## SHA-256 Checksums

```text
61bcaf5c4f81ef1f6bb247114ac51155e32ed714eca371f207a0793928771842  spi-master/SPI_Master.v
2cdd665959f683806da46daa273688e1a3b2aad53900b068ff4340d697af4f2c  spi-master/SPI_Master_With_Single_CS.v
70d8e8c8ebfd22b8b1ffed7c077864c1944217a3e844f79cd3807cc41cf449d7  verilog-ethernet/axis_gmii_rx.v
5502c8203b0dfc7246c1a2de93e60c199ded3c1d7840b106350d714f72a9a079  verilog-ethernet/lfsr.v
9c4e05759f356e9ddd91af6981a1fcc10466cad0af6e5afb6553787fe9ea0328  verilog-i2c/i2c_master.v
64dac1c393ddd30263247e7679f3c8c4b3833753aa6128a90675914bbf6460ad  verilog-i2c/i2c_slave.v
e686104e5ff2d25fa1504e8d08259cef508f2ec9c9e8cfa63364f3fcb39b9f5c  verilog-uart/uart_rx.v
e9559ddebf124f8fbface06bf7091296baa78c7acab95a36b40a919663349d34  verilog-uart/uart_tx.v
4f91abcd67ff180afadbad06c3b44d33c9f1d69bfaeae3b5696be112efae35c9  verilog-uart/uart.v
48bb6b06b9973cb687ebee134c2490fed477305aa656e73ed53a7f1bab8212d1  LICENSES/spi-master.LICENSE
8ea57f95365e9b16a5b516f422b71269183a1ae53bab5878ae6d69039e58fe77  LICENSES/verilog-ethernet.LICENSE
9a3d2d9df500459598f939d20f659191c73881eb8d88fd24d0f81a12438320ea  LICENSES/verilog-i2c.LICENSE
e976f1560229f2e4259c993745637435e2d8f969c91bf73651443aea4438d142  LICENSES/verilog-uart.LICENSE
```

## Simulator Compilation Notes

- All nine vendored Verilog files compile with zero modifications under `iverilog -g2005` alongside `v02/rtl/*.v`, `src/*.v`, and the IHP SRAM behavioral models.
- Because `verilog-i2c` and `verilog-uart` omit `` `default_nettype `` directives while BRAAVOS RTL sets `` `default_nettype none ``, `v02/test/Makefile.interop` passes the third-party Verilog files before BRAAVOS RTL sources (and `axis_gmii_rx.v` concludes with `` `resetall ``).
- Note on `nandland/spi-slave` (not vendored): upstream `SPI_Slave.v` (`e12af348`) omits `w_CPOL` from `w_SPI_Clk` (`assign w_SPI_Clk = w_CPHA ? ~i_SPI_Clk : i_SPI_Clk;`) and assigns a continuous driver to `output reg o_SPI_MISO`, preventing clean `-g2005` compilation and Mode 2/3 interoperability. `nandland/spi-master` (`SPI_Master.v` + `SPI_Master_With_Single_CS.v`) implements all four CPOL/CPHA modes (0 through 3) cleanly under `-g2005` and is used directly with BRAAVOS operating as a full-duplex 4-mode SPI peripheral.
