# RP2040 / Raspberry Pi Pico (non-W). USB serial only; no motor-control input.
from machine import Pin, disable_irq, enable_irq
from time import ticks_ms, sleep_ms
from encoder import Counter
# 驱动器侧 PWM 有外置下拉。输出从创建起始终为零，固件没有使能命令。
safe_outputs = tuple(Pin(n, Pin.OUT, value=0) for n in (2, 3, 4, 5))
a, b, c, d = (Pin(n, Pin.IN, Pin.PULL_DOWN) for n in (6, 7, 8, 9))
left = Counter((a.value() << 1) | b.value())
right = Counter((c.value() << 1) | d.value())
def left_changed(_):
    left.feed((a.value() << 1) | b.value())
def right_changed(_):
    right.feed((c.value() << 1) | d.value())
for pin, handler in ((a,left_changed),(b,left_changed),(c,right_changed),(d,right_changed)):
    pin.irq(trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING, handler=handler)
print("t_ms,left_x4,right_x4,left_invalid,right_invalid")
while True:
    irq = disable_irq()
    row = (ticks_ms(), left.count, right.count, left.invalid, right.invalid)
    enable_irq(irq)
    print("%d,%d,%d,%d,%d" % row)
    sleep_ms(100)
