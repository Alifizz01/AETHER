# UIUC propeller data

Measured wind-tunnel data from the **UIUC Propeller Data Site**, Volume 1
(J.B. Brandt, R.W. Deters, G.K. Ananda, O.D. Dantsker, M.S. Selig, University of Illinois
at Urbana-Champaign): https://m-selig.ae.illinois.edu/props/propDB.html

Files are unmodified downloads (2026-10-05).

| File | What |
|---|---|
| `apcsf_10x7_static_kt0827.txt` | APC Slow Flyer 10x7, static (J = 0): RPM, CT, CP |
| `apcsf_10x7_kt0828_3008.txt` | same prop in a tunnel at ~3008 rpm: J, CT, CP, eta |
| `apcsf_10x7_kt0830_3999.txt` | ~3999 rpm |
| `apcsf_10x7_kt0831_5003.txt` | ~5003 rpm |
| `apcsf_10x7_kt0833_6006.txt` | ~6006 rpm |

Definitions (UIUC convention): n = rev/s, D = diameter,
J = V / (n D), CT = T / (rho n^2 D^4), CP = P / (rho n^3 D^5), so the torque coefficient is
c_q = CP / (2 pi).
