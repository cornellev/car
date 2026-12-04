# RP2040_MCP251863_Driver
A driver for the RP2040 to interface with the MCP251863 CAN FD controller and transceiver.

The chip holds frames in FIFOs: queues in its own memory. The RP2040 puts a frame into a TX
(transmit) FIFO, and the chip sends it on the bus. Frames the chip receives wait in an RX (receive)
FIFO until the RP2040 reads them. Register reads and writes use plain SPI, which waits until each
transfer is done. Moving a frame into or out of a FIFO uses DMA instead: the RP2040's DMA hardware
copies the bytes in the background, and the code checks back until the copy is done.

The chuds transport in `../chuds/include/chuds/mcp_transport.hpp` is the reference user of this
driver. Its `send()`, `recv()`, and `retry_init()` show the sequences below with full error
handling.

## Bring-up

```cpp
MCP251863 mcp(spi0, csPin, stbyPin, intPin, int0Pin, int1Pin);

mcp.init();                       // reset, bus speeds, interrupts, DMA, transceiver on
mcp.configureTxFifo(0);           // init() configures no FIFOs
mcp.configureRxFifo(1, 0, 0, 0);  // filter 0, SID 0, mask 0: accept every standard id
mcp.begin();                      // leave configuration mode for CAN FD normal mode
```

`init()` leaves the chip in configuration mode, so FIFOs and filters go between `init()` and
`begin()`. FIFO and filter numbers run 0 to 30. Calls return an `Error`, or a `Result<T>` when they
return a value.

The defaults assume a 40 MHz CAN clock: 500 kbit/s while nodes compete for the bus, 2 Mbit/s for
the data, and FIFOs that hold 8 frames of up to 64 bytes. TDC (transmitter delay compensation) is
on: the chip corrects for its own transceiver's delay, which the 2 Mbit/s rate needs. Pass an
`InitConfig` to `init(config)` to change the bus timing, the clock multiplier (PLL), TDC, receive
timestamps, FIFO sizes, or payload sizes. Named timing presets for a 40 MHz clock:

```cpp
config.nominalBitTiming = kBitTiming500K40MHz;
config.dataBitTiming = kBitTiming2M40MHz;
```

## Send

```cpp
mcp.start_push_canfd(0, 0x123, payload, len, true);  // fifo, id, data, len, brs, extended_id
while (mcp.poll_push() == Error::Busy) {}            // wait for the DMA push
mcp.request_send(0);                                 // the FIFO sends its frames onto the bus
mcp.clear_send();                                    // required before the next push
```

For full control over the frame, use `start_push_frame(fifo, frame)` with a `CanFdFrame`. It sets
every frame option: 11-bit or 29-bit ids, classic CAN or CAN FD, whether the data uses the faster
rate, and the rest of the CAN FD flag bits.

## Receive

```cpp
if (mcp.start_pop_canfd(1) == Error::None) {  // Error::RxFifoEmpty when nothing is waiting
    while (mcp.poll_pop() == Error::Busy) {}
    Result<CanFdFrame> frame = mcp.get_read_frame();
    // frame->id, data, len, brs, esi, ide, fdf, filter_hit, timestamp
}
```

`abort()` stops a stalled DMA transfer. `recover()` reinitializes the chip after a timeout.

## Status

Use `getStatus()` for the chip's interrupt flags, bus errors, error counts, and error state
(error-passive and bus-off are explained in
[`../chuds/README.md`](../chuds/README.md#troubleshooting)). Use `getFIFOStatus(fifo)` for FIFO full/empty, RX overflow, TX attempts exhausted,
arbitration lost, aborted, and TX error flags, and `clearRxOverflow(fifo)` to clear an overflow.
`getStats()` returns counters the driver keeps, such as frames sent and received, DMA timeouts, and
recoveries.

## Examples

`examples/` holds TX and RX pairs for interrupt-driven receive and for multiple FIFOs. The build
compiles them, so they stay in step with the API.
