# Tuning the controller

1. Upload `PID_Tuner.ino` to the Pico 2 with the Arduino IDE.
2. Open the Serial Monitor at **115200 baud**. Send `help` to see the commands.
3. Start a run with the button on GP15 or the `g` command.
4. Change one setting at a time (`kp`, `kd`, `kh`, and so on) and run it again, since changing several makes it hard to tell what helped. `history` compares the last 10 runs.
5. Copy the final values into the constants at the top of `PID_Drive.ino`.
6. Write down the final values in [`PID_Constants.md`](PID_Constants.md).

Tune in this order: `kp`, then `kd`, then `kh`, then `mind`, then `ki`, then `cruise`.
