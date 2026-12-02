from time import sleep

import pygame

pygame.init()
if pygame.joystick.get_count() == 0:
    raise SystemExit("No controller found.")

controller = pygame.joystick.Joystick(0)
print("Controller:", controller.get_name(), flush=True)

for sample in range(100):
    pygame.event.pump()  # Refresh input before reading the current state.
    buttons = []
    axes = []

    for i in range(controller.get_numbuttons()):
        if controller.get_button(i):
            buttons.append(i)

    for i in range(controller.get_numaxes()):
        axes.append(round(controller.get_axis(i), 2))

    print("Buttons held:", buttons, "| Axes:", axes, flush=True)
    sleep(0.2)

pygame.quit()
