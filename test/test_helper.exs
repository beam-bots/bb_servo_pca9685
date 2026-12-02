# SPDX-FileCopyrightText: 2025 James Harton
#
# SPDX-License-Identifier: Apache-2.0

Application.ensure_all_started(:mimic)

ExUnit.start()

Mimic.copy(BB)
Mimic.copy(BB.Actuator)
Mimic.copy(BB.Process)
Mimic.copy(BB.PubSub)
Mimic.copy(BB.Robot)
Mimic.copy(BB.Safety)
Mimic.copy(Circuits.GPIO)
Mimic.copy(Circuits.I2C)
Mimic.copy(PCA9685)
Mimic.copy(PCA9685.Device)
