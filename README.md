# e1000

Intel 82540EM Gigabit Ethernet NIC IP (`RegIf` APB4 slave + optional `RegManager` TX/RX ring DMA).

## Features

- `CTRL`/`STATUS` link configuration, `EERD` MAC EEPROM reader, `RAL0`/`RAH0` MAC filter.
- `IMS`/`IMC` interrupt masking and read-to-clear `ICR` (`0xC0`), `RCTL`/`TCTL` + TX/RX ring head/tail pointers (`RDH/RDT`, `TDH/TDT`).
- Internal PHY loopback supporting both PIO frame loopback (`tx_data`/`rx_data`) and `RegManager#(32,32)` descriptor DMA (`dma: true`).
