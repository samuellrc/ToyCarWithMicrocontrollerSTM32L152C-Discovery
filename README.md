# ToyCarWithMicrocontrollerSTM32L152C-Discovery
Using the program STM32CubeIde , you can create this toy car with the next code and some features

WHEELS:
The left wheel use PB10 for the IN2, using a timer, and Pb12 for the IN1.
The right wheel use PB11 for the IN4, using a timer, and PB13 for the IN3.

BUZZER:
Use PB8 with a timer using TOC

ECHO AND TRIGGER:

PC6 and PC8 for the front and back trigger,respectively, PC7 and PC9 for their echos, respectively too, these echos use both timers with the TIC mode.

POTENTIOMETER:

PA2 in an analogic mode.

OTHER IMPORTANT FEATURES:
TIM3 AND TIM4 WITH INTERNAL CLOCK
USART1 WITH ASYNCHRONOUS MODE AND GLOBAL INTERRUPTION, USE OF PB6 FOR TRANSMISSION AND PB7 FOR RECEPTION, BAUDRATE OF 9600, 8 BITS OF WORDLENGTH, NO PARITY.

MORE OPTIMAL DISABLE LCD.


