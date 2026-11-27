# CW PID SOP

STEMlab 125-14, tested on Ecosystem 1.04. IN1 → 50 Hz digital LPF → 1 kHz ARM PID → OUT1. No custom FPGA, SCPI or TTL required.

## 1. New Red Pitaya

1. Boot from a compatible [official OS image](https://redpitaya.readthedocs.io/en/latest/quickStart/SDcard/SDcard.html). Connect power and Ethernet.
2. SSH from the PC: `ssh root@rp-XXXXXX.local` (last six MAC digits). Verify the host key and enter the board password "root".
3. In the SSH:

   ```bash
   hostname -I
   which gcc
   command -v flock
   ls /opt/redpitaya/include/rp.h /opt/redpitaya/lib/librp.so
   ```

4. Use the stock FPGA image. Close other ADC/DAC applications. If a custom bitstream was loaded, restore the stock image first.
5. On the PC, install Jupyter and its dependencies if needed:

   ```python
   %pip install paramiko pandas matplotlib
   ```

## 2. Setup (once per board)

Connect OUT1 directly to IN1. Verify the ADC is in LV range (the small black box).

Open `CW_PID_Setup.ipynb`, change `HOST`, keep the default loopback settings and select **Run All**. Enter the SSH password when prompted.

The notebook stops active SCPI/nginx services, uploads and compiles the controller in `/root/cw_pid/`, benchmarks the disarmed loop, enables OUT1, tests loopback and HOLD for 60 s, saves CSV, and stops the controller (also on test failure).

Expected: ~1 kHz update rate, ~1907 S/s ADC, no change in DAC command/integrator or additional DAC writes during HOLD, and convergence to 0.2 V after RESUME. Confirm output is disabled and the process has exited before rewiring. If any test fails, investigate before next step.

## 3. Operation

Open `CW_PID_Operation.ipynb`. Set `HOST`, target, bias, gains, polarity and output limits for the actual cavity. Run the settings and interface cells, then the Connect cell. No recompilation.

| Command | Function |
|---|---|
| `start()` | Connect and start disarmed in HOLD |
| `benchmark(10)` | Check timing before arming |
| `arm()` | Enable OUT1 at the configured bias |
| `manual(BIAS_V)` | Set a manual voltage in HOLD |
| `resume()` | Start or resume PI |
| `hold()` | Freeze output command and integral |
| `apply_parameters()` | Apply edited settings in HOLD |
| `lock.status()` | Read status |
| `plot(20)` | Plot recent telemetry |
| `save_csv()` | Save buffered telemetry |
| `stop()` | Stop and disable output |

Run operation cells individually: Run All would also execute HOLD, tuning and STOP. Keep the kernel running. The ~5 s heartbeat timeout attempts to stop and disable output if the connection is lost.

Common error: if you see error like "authentication failed", it means you forgot to put in the password!!


## 4. Bench reference (27 Nov 2026)

- 1 kHz PI, 1907.4 S/s ADC, ~180 Hz telemetry.
- 60.10 s HOLD: unchanged digital output and integral, zero new DAC writes; filtered loopback ADC noise 46.77 µV RMS.
- Electrical tracking bandwidth: ~6.8 Hz (Kp/Ki = 0.2/40), ~18.5 Hz (0.4/80). Retune for the cavity.
- Controller core unchanged. Revised notebooks passed Python syntax and mock C compilation checks; new-board commissioning and optical locking remain unverified.
