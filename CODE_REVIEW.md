# Code Review: FOC2 - Field Oriented Control Firmware for B-G431B-ESC1

## Critical Bugs

### 1. Missing braces in CAN receive loop (`main.c:215-216`) — P0

The `while` loop has no braces, so only the `if` statement on the next line is the loop body. If `HAL_FDCAN_GetRxMessage` fails, this becomes an infinite loop since nothing consumes the FIFO.

```c
// Current (broken):
while( HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1,FDCAN_RX_FIFO0)!=0)
    if (HAL_FDCAN_GetRxMessage(...) == HAL_OK) { ... }

// Fix:
while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) != 0) {
    if (HAL_FDCAN_GetRxMessage(...) != HAL_OK)
        break;
    // ... handle message ...
}
```

### 2. CAN payload out-of-bounds access (`main.c:244,254`) — P0

When `payload_length==3`, `RxData[4]` is accessed (6th byte). When `payload_length==5`, `RxData[5]` is accessed (6th byte). Both read beyond the valid payload data.

### 3. CAN bus termination macros both defined (`main.c:46-47`) — P2

Both `CAN_BUS_TERMINATION_OFF` and `CAN_BUS_TERMINATION_ON` are defined simultaneously, making `#ifdef CAN_BUS_TERMINATION_ON` always true.

### 4. Duplicate register write in calibration (`foc.c:256`) — P3

`REG_MOTOR_SYNCHRO_H` is set to 0 twice; likely a copy-paste error.

## Concurrency / Race Conditions

### 5. Shared ISR/main-loop variables missing `volatile` — P1

`foc_state`, `setpoint_torque_current_mA`, `setpoint_flux_current_mA`, and other variables in `foc.c` are written from the main loop and read from the ADC ISR without `volatile` or memory barriers.

`regs[]` is accessed from the CAN ISR, FOC ISR, and main loop simultaneously. Multi-byte register writes (L/H pairs) could be read in a half-updated state.

### 6. `can_armed` and `can_last_time` not volatile — P1

Written in `HAL_FDCAN_RxFifo0Callback` and read/written in the main loop without `volatile` qualifier.

## Memory Safety

### 7. Dynamic allocation with `calloc` on embedded target (`position_sensor.c:48`) — P1

Return value never checked for `NULL`. Should use static allocation on a bare-metal STM32.

### 8. `abs()` used on float values (`position_sensor.c:155,202`) — P2

`abs()` is for integers; `fabsf()` should be used. May silently truncate to int.

## Logic Issues

### 9. Division by zero in frequency calculations (`main.c:574-575`) — P1

`HAL_GetTick()` returns 0 on the first tick after reset.

### 10. `pow(2, 12)` computed at runtime (`position_sensor.c:147,178`) — P2

Calls double-precision `pow()` every cycle for a constant. Use `4096.0f`.

### 11. Unsigned comparison can never be negative (`position_sensor.c:110`) — P3

`delta_t_us` is `uint16_t`, so `delta_t_us < 0` is always false.

### 12. Redundant `*1.0f` multiplications (`main.c:552-557`) — P3

No-op multiplications add clutter.

## Error Handling

### 13. CORDIC failure silently ignored (`cordic.h:72-78`) — P2

If `HAL_CORDIC_Calculate` fails, cosine/sine are left as 0, producing incorrect PWM. Should set a hardware error flag.

### 14. `API_FOC_Torque_Disable()` uses `HAL_Delay` (`foc.c:120`) — P2

May deadlock if called from ISR context.

## Summary

| Priority | Issue | Location |
|----------|-------|----------|
| **P0** | Missing braces in CAN receive loop (infinite loop risk) | `main.c:215` |
| **P0** | CAN payload out-of-bounds access | `main.c:244,254` |
| **P1** | Shared ISR/main-loop variables missing `volatile` | `foc.c` globals |
| **P1** | Division by zero in frequency calculation | `main.c:574-575` |
| **P1** | `calloc` without NULL check on embedded target | `position_sensor.c:48` |
| **P2** | `abs()` on float (should be `fabsf()`) | `position_sensor.c:155,202` |
| **P2** | CAN termination macros both defined | `main.c:46-47` |
| **P2** | CORDIC error silently ignored | `cordic.h:72` |
| **P2** | `pow(2,12)` at runtime | `position_sensor.c:147,178` |
| **P2** | `HAL_Delay` in potentially ISR-called path | `foc.c:120` |
| **P3** | Unsigned < 0 dead code | `position_sensor.c:110` |
| **P3** | Redundant `*1.0f` multiplications | `main.c:552-557` |
| **P3** | Duplicate register write | `foc.c:256` |
