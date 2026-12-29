# QM-RDK signal processing specification

Defines how captured ADC frames are turned into range, Doppler and
time-history products. It replaces the processing of the vendor Windows GUI
and MATLAB scripts. Acquisition is defined in [protocol.md](protocol.md).

## 1. Symbols

| Symbol | Meaning | Value / unit |
|--------|---------|--------------|
| `c` | speed of light | 299 792 458 m/s |
| `fs` | ADC sample rate (measured; 16 MHz / 728 from the controller clock, not locked to the sweep reference; the vendor documents 20 000). CV firmware: exactly `F_REF / R` (protocol §6.2) | 21 977 Hz; CV firmware 25 000 Hz by default |
| `N` | samples per capture | 1 – 4096 |
| `f0`, `f1` | sweep start / stop frequency (read back from the device) | Hz |
| `B` | swept bandwidth `f1 - f0` | Hz, ≤ 100e6 |
| `fc` | centre frequency `(f0 + f1) / 2`; in CW type `fc = f0` | Hz |
| `lam` | wavelength `c / fc` | m |
| `T` | one-way ramp time | s |
| `Nr` | samples per ramp `T * fs` | not an integer (351.6 for 16 ms); CV firmware: `round(T * fs)`, an integer |
| `mu` | sweep slope `B / T` | Hz/s |
| `R` | target range | m |
| `v` | target radial speed, positive approaching | m/s |

## 2. Input

A capture is `N` unsigned 16-bit codes plus the read-back sweep parameters
and a host timestamp. Conversion to volts:

```
x[n] = code[n] * 5 / 65535 - 2.5        n = 0 .. N-1
```

Full scale is a sine of amplitude `A_fs = 2.5 V`. All level outputs are in
dBFS relative to `A_fs`. (The vendor plots label the same quantity "dBm";
the board is not power-calibrated and no dBm output is defined.)

All processing uses float64 NumPy arrays; batched products operate on
`[captures, samples]` arrays without Python-level loops.

## 3. Signal model

The receiver mixes the echo with the transmitted signal (homodyne, single
real channel). For a scatterer with round-trip delay `tau = 2R / c` the
intermediate-frequency output is

```
s(t) = a * cos(2*pi * f_tx(t) * tau + theta)
```

where `f_tx(t)` is the instantaneous transmit frequency. Consequences that
the rest of this document relies on:

1. **Static scene: `s` depends on time only through `f_tx(t)`.** A triangle
   sweep therefore produces an IF signal that is periodic with period `2T`
   and mirror-symmetric about every turnaround.
2. **Within a ramp** `f_tx = f0 + mu*t`, so a static scatterer produces a
   tone at the beat frequency

   ```
   f_b = mu * tau = 2 * R * B / (c * T)        R = c * T * f_b / (2 * B)
   ```
3. **A moving scatterer** adds the Doppler shift `f_d = 2 * v / lam`:

   ```
   up ramp:    f_up = | f_b - f_d |
   down ramp:  f_dn = | f_b + f_d |
   CW:         f    = | f_d |
   ```
4. The channel is real, so the sign of a frequency is not observable: CW
   mode cannot tell approaching from receding.

(The vendor manual's Doppler formula omits the two-way factor of 2; the
relations above are the ones used.)

Derived limits:

| Quantity | Expression | With `B` = 100 MHz, `T` = 16 ms, `N` = 4096 |
|----------|------------|------|
| Range resolution | `c / (2B)` | 1.5 m |
| Unambiguous range (Nyquist) | `(Nr / 2) * c / (2B)` | 264 m |
| Beat frequency per metre | `2B / (cT)` | 41.7 Hz/m |
| CW speed resolution | `(fs / N) * lam / 2` | 0.34 m/s |
| CW maximum speed | `(fs / 2) * lam / 2` | 686 m/s |
| Ramps per capture | `N / Nr` | 11.6 |
| Range-Doppler unambiguous speed (§8) | `± lam / (8T)` | ± 0.96 m/s |

The CLI and calibration default to `T` = 8 ms (unambiguous range 132 m).
A shorter ramp moves a target to a higher beat frequency, away from the
low-frequency noise around the leakage, and raises its SNR for the same
capture time; it also shortens the unambiguous range, beyond which strong
returns alias into the image. `tools/ramp_compare.py` measures the trade on
the rail. Calibration constants `n0` and `fs` are per ramp time.

## 4. Sweep segmentation

Range processing operates on single ramps. The device provides no sync
channel, so the position of the ramps inside a capture must be established.

### 4.1 Segmentation source

In order of preference:

1. **Firmware timing** for USB frames. The firmware restarts the sweep for
   every capture (protocol §3.4), so turnarounds sit at fixed positions
   `n_0 + k * Nr` in every frame and ramp direction is known. `n_0` and the
   restart transient length are board constants. §4.2 is run as a
   self-check and to refine `n_0` to sub-sample precision.
2. **Mirror-symmetry estimator** (§4.2) for continuous recordings from the
   audio tap, where no frame boundary marks the sweep.

With CV firmware the device timing (`fs`, `n0`, `first_up`, protocol §6.3)
and the measured `if_delay` ([calibration.md](calibration.md), CV firmware)
give the segmentation directly: `n_0 = n0 + if_delay * fs`
(`Calibration.with_timing`), with no restart transient on continuous sweeps.

Because `Nr` is not an integer, ramp boundaries fall at fractional sample
positions and §4.3 resampling applies to every product that combines ramps
coherently.

### 4.2 Mirror-symmetry estimator (triangle sweeps)

By §3 item 1, the capture is mirror-symmetric about each turnaround, and
turnarounds repeat every `Nr` samples. Requires `N >= 2 * Nr`.

1. Remove the mean of `x`.
2. Autoconvolution, via one real FFT of length `L >= 2N - 1`:

   ```
   a[m] = sum_n x[n] * x[m - n]        m = 0 .. 2N-2
        = irfft( rfft(x, L)^2 )
   ```
   `a[m]` correlates the capture with its own reflection about the
   half-sample position `m / 2`.
3. Normalise by the energy of the overlapping samples (prefix sum of `x^2`):

   ```
   lo[m] = max(0, m - N + 1),  hi[m] = min(m, N - 1)
   rho[m] = a[m] / sum_{n = lo..hi} x[n]^2        in [-1, 1]
   ```
4. Keep only lags whose overlap `hi - lo + 1 >= Nr`, and fold them onto one
   turnaround period:

   ```
   J[p] = mean_j rho(p + 2*Nr*j)        p = -1 .. ceil(2*Nr)
   ```
   `2*Nr` is not an integer, so `rho` is needed at the fractional lags
   `p + 2*Nr*j`. The numerator is evaluated exactly (band-limited) by
   applying the fractional part of `2*Nr*j` as a linear phase to
   `rfft(x, L)^2` before the inverse FFT (one inverse FFT per fold index `j`,
   batched); the slowly varying energy normaliser is interpolated linearly.
5. `p_hat = argmax J` over `p = 0 .. ceil(2*Nr) - 1`, refined to sub-sample
   precision by a three-point parabolic fit through `J[p_hat - 1 .. p_hat + 1]`.
   Turnarounds lie at `n_k = p_hat / 2 + k * Nr`; both turnaround kinds are
   mirror points, so the estimate is reported modulo `Nr` as the first
   turnaround in `[0, Nr)`.
6. Output: that position and the quality figure `J[p_hat]` (1 for a
   noiseless static scene when the mirror point lies on the lag grid,
   marginally below otherwise). The figure is stored with every product.

Properties and limits:

* The estimate is biased by the group delay of the IF filter; the bias is
  common to all ramps and is absorbed by the guard interval (§4.3).
* Which turnaround is the top and which the bottom of the triangle is not
  observable from a static scene. Ramps are therefore labelled as two
  alternating sets, `E` (even) and `O` (odd), not as up/down, unless source 1
  is available. Range magnitude products do not depend on the labelling.
* Validity rests on static clutter dominating the capture, which is the
  normal case; a capture dominated by movers lowers `J[p_hat]`.

### 4.3 Ramp extraction

For each pair of adjacent turnarounds, extract the samples between them,
discarding a guard of `Ng` samples at each end to remove the turnaround
transient of the PLL and IF filter. `Ng` is derived from the measured IF
filter settling time (implementation plan, phase 0); it is a property of the
board, not a per-scene setting. Usable ramp length `Nu = Nr - 2*Ng`.

Fractional turnaround positions are applied as a fractional delay so that
all ramps of all captures of a recording are sampled on the same
sweep-frequency grid. With turnarounds `n_k = n_0 + k*Nr` and `Nu =
floor(Nr - 2*Ng)`, sample `m = 0 .. Nu-1` of the ramp from `n_k` to
`n_(k+1)` is taken at the fractional position

```
n_k + Ng + m           ramp in which frequency rises (set 0)
n_(k+1) - Ng - m       ramp in which frequency falls (set 1, time-reversed)
```

so both sets index increasing sweep frequency `f0 + mu*(Ng + m)/fs`. Values
at fractional positions come from a Kaiser-windowed sinc interpolator
(half-width 16 samples, window designed for 80 dB), applied to all ramps of
a batch of frames as one sparse matrix product. A ramp is used only if the
interpolator support of all its samples lies inside the frame; the two sets
are truncated to the same count `M`. Direction labels (`first_up`) refer to
the ramp that begins at `n_0`; `n_0` may be any real and is normalised to the
first turnaround at or after sample 0, flipping the label for an odd shift.
`Ng` at least the interpolator half-width keeps the support off the
turnaround kink. Output: `ramps[set, ramp, Nu]`.

### 4.4 Sawtooth segmentation

A sawtooth sweep (CV firmware, type 4) has one set of ramps, starting at
`n_0 + j*P` with period `P = (T + dwell) * fs` samples
(`Calibration.period(sweep)`), all sweeping in the `first_up` direction.
Sample `m` of ramp `j` is taken at `n_0 + j*P + Ng + m`, or for falling ramps
at `n_0 + j*P + Nr - Ng - m` (time-reversed), so the set indexes increasing
sweep frequency as in §4.3, with the same interpolator, length `Nu` and
support rule. The dwell between ramps is discarded. Output:
`ramps[1, M, Nu]`; products that average over sets (§5, §9.1, §11.2) apply
unchanged.

## 5. Range profile

Per ramp `r[n]`, `n = 0 .. Nu-1`:

1. Subtract the ramp mean.
2. Multiply by window `w[n]` (default Hann; any `scipy.signal.windows`
   window selectable, in its symmetric form so that the kernel is real
   about the ramp centre, §11.2).
3. Real FFT of length `Nfft = Nu * z` (zero-padding factor `z`, default 4,
   rounded up to a fast length), positive half `k = 0 .. Nfft/2`, multiplied
   by `2 / sum(w)` (|X| is the tone amplitude in volts) and by the
   ramp-centre phase reference of §11.2 step 4.
4. Level:

   ```
   P[k] = 20 * log10( 2 * |X[k]| / (sum(w) * A_fs) )        dBFS
   ```
5. Range axis:

   ```
   R[k] = k * (fs / Nfft) * c * T / (2 * B) - R_cal        k = 0 .. Nfft/2
   ```
   `R_cal` is the fixed delay of cables, antennas and IF filter expressed as
   range, obtained once from a target at a surveyed distance and stored in
   the user configuration (default 0).

Combination within a capture:

* **Coherent** (default): mean of the complex spectra of the ramps of each
  set, then the mean of the two sets' powers. Gains `10*log10(M)` dB in
  signal-to-noise for static targets; combining the sets in power keeps
  movers (different beat frequency on rising and falling ramps) and is
  independent of the direction labelling.
* **Noncoherent**: mean of `|X|^2` over all ramps of both sets.

Optional range compensation multiplies `|X[k]|` by `R[k]^2`, the two-way
spreading of a point target.

### 5.1 Vendor-equivalent spectrum

For comparison with data and plots from the vendor software, the unsegmented
product is also provided: FFT of the whole capture, rectangular window,
`Nfft = 7N`, level `20*log10(|X| / Nfft)`, same range axis expression with
`R_cal = 0`. It mixes both ramp directions and the turnaround transients and
is not used for any other product.

## 6. Clutter suppression

| Method | Definition | Requirement |
|--------|------------|-------------|
| Two-pulse canceller | `d_i = ramp_i - ramp_(i-1)` between consecutive ramps of the same set, before §5 | same capture: exact; across captures: needs §4.3 alignment |
| Background subtraction | subtract the mean ramp of a reference recording of the empty scene | reference recorded with identical sweep parameters |
| Mean removal | subtract the per-recording mean ramp (over slow time) | at least 2 ramps |

The canceller between same-set ramps of one capture has pulse interval `2T`
and amplitude response `2 * |sin(2*pi * f_d * T)|` for a target with Doppler
`f_d`: nulls at `v = k * lam / (4T)`.

Cancellation across captures is limited by residual alignment error; a
residual of `delta` seconds leaves `2 * |sin(pi * f_b * delta)|` of a
static return at beat frequency `f_b`. Where the residual is unacceptable,
the noncoherent variant subtracts ramp spectrum magnitudes instead.

## 7. Doppler (CW type)

1. Subtract the capture mean.
2. Window (default Hann), real FFT of length `N * z`.
3. Level as §5 step 4.
4. Speed axis `v[k] = k * (fs / Nfft) * lam / 2`, unsigned.

Doppler versus time inside a capture uses `scipy.signal.ShortTimeFFT` with
segment length `Ns` and hop `Ns / 2`: speed resolution
`(fs / Ns) * lam / 2`, time resolution `Ns / fs`.

## 8. Range–Doppler map (triangle type)

Uses the `M` ramps of one set in a capture; needs `M >= 2`.

1. Fast time: complex range spectra per ramp (§5 steps 1–3), giving
   `X[m, k]`.
2. Slow time: window across `m` and FFT of length `M * z`, shifted so zero
   Doppler is centred.
3. Axes: range as §5; speed
   `v[j] = j * lam / (2 * 2T * Mfft)` for `j = -Mfft/2 .. Mfft/2 - 1`.

Unambiguous speed `± lam / (8T)`, speed resolution `lam / (4 * T * M)`,
range extent `(Nu / 2) * c / (2B)`. Short ramps trade range extent for
speed span at constant range resolution. The speed sign is defined only when
ramp direction is known (§4.2).

Single-target range and speed from one triangle (requires known ramp
direction): with peak beat frequencies `f_up`, `f_dn` of the same target,
`f_b = (f_up + f_dn) / 2` and `f_d = (f_dn - f_up) / 2`.

## 9. Time histories

A recording is a sequence of captures with host timestamps; captures are
not contiguous (protocol §3.4), so the time axis is the timestamp vector,
not a uniform grid.

| Product | Rows | Columns |
|---------|------|---------|
| Raw versus time | capture | sample |
| Range–time intensity | capture | range profile (§5), optionally after §6 |
| Doppler–time intensity | capture, or STFT segment within capture | Doppler spectrum (§7) |

Display scaling: levels relative to the recording maximum with a selectable
dynamic range, colour map linear in dB.

### 9.1 Drift of a static capture

`qmrdk drift` (`qmrdk/drift.py`) measures whether a rail scan stays
coherent and whether one background reference covers it, from a long
static capture (`qmrdk capture --interval --temperature`):

1. Per frame, ramps of each direction (§4.3, calibration `fs`, `n0`, `ng`)
   are averaged and transformed (§5).
2. The line bins are the `--lines` strongest peaks (default 3) beyond the
   zero-range main lobe of the mean frame, reported as `target`, `line2`,
   ...; the leakage bin is the strongest inside it (DC excluded). Lines that
   do not move with the radar (internal reflections) are tracked alongside
   the scene.
3. Phase per direction is unwrapped over frames, referenced to the first
   frame and averaged over the two directions; the equivalent range drift is
   `c phi / (4 pi f_m)`. Its sign holds only with a calibrated `first_up`.
   The leakage line overlaps its own image, so its range scale is nominal.
4. Reported per line: frame-to-frame noise (rms second difference / √6),
   span, amplitude std (dB), residual `|z − z̄|² / |z̄|²` (dB) against the
   mean as a background reference, least-squares rate (mm/min) and
   temperature coefficients (deg/°C, mm/°C) with standard errors, and the
   overlapping Allan deviation of the range drift at octave `tau`.

The phase of a windowed bin also carries the line's image and the
neighbouring lines' sidelobes, which bias the coefficients by a fraction
of the order of their relative level at the bin.

## 10. Detection

Optional peak extraction on a range profile or Doppler spectrum in the
power domain:

1. Cell-averaging CFAR with `Nc` reference cells split either side of the
   cell under test and `Ngc` guard cells. For a design false-alarm
   probability `Pfa` the threshold multiplier is

   ```
   alpha = Nc * (Pfa^(-1/Nc) - 1)
   ```
   `Ngc` equals the main-lobe half-width of the chosen window in bins
   (window bandwidth × `z`).
2. Local maxima above threshold are refined by a three-point parabolic fit
   in dB and reported as (range or speed, level).

## 11. Synthetic aperture imaging

The radar is moved along a straight rail (aperture length `L`, 0.85 m for the
kit sled) and a two-dimensional image of the scene is formed from captures
taken at known positions. Rail axis `x`, ground range `y`, antenna height
ignored unless configured.

### 11.1 Acquisition

* Stop-and-go: move, settle, capture one frame, repeat. One frame per
  position is sufficient; no streaming is required.
* Triangle sweep (AUTO). All positions use identical sweep parameters.
* Position spacing `dx <= lam_min / (4 * sin(theta_max))`, where
  `lam_min = c / f1` and `theta_max` is the largest off-boresight angle from
  which significant energy is received; `theta_max = 90 deg` gives
  `dx <= lam_min / 4` (30 mm), which is always alias-free.
* The scene must not change during the scan. Position error must be small
  against `lam / 8` (15 mm): millimetre repeatability is required of the
  sled.
* A recording stores the commanded and, if the sled reports it, the measured
  position of every capture (`x_pos`).

### 11.2 Per-position phase history

1. Segment and align ramps (§4), with fractional alignment, so every ramp of
   every position is sampled on the same sweep-frequency grid starting at
   `f0 + mu * Ng / fs`.
2. Coherent mean of all ramps of the capture (both sets after reversal).
3. Optional background subtraction: subtract the mean over positions (removes
   antenna leakage and returns that do not vary along the rail), or a
   reference scan of the empty scene. The mean over positions is a high-pass
   filter in slow time: it also removes the aperture-mean part of a target's
   phase history, which noticeably distorts the cross-range response of a
   target whose phase varies little along the rail (broadside, long range).
   A change image instead subtracts, in volts and before segmentation, the
   frames of a reference scan taken at the same positions with the same
   sweep and frame length: everything common to both scans (static scene,
   leakage, rail and mount) cancels coherently and only what changed
   remains, without the slow-time high-pass of the mean. No further
   background subtraction is applied by default.
4. Window, zero-pad, FFT, keep the positive-frequency half, and multiply
   bin `k` by `exp(j * 2*pi * k * (Nu - 1) / (2 * Nfft))` so that phase is
   referenced to the centre of the ramp: complex range profile `p_n[k]` for
   position `n`, on the raw range axis `k * (fs / Nfft) * c * T / (2 * B)`
   (§5 without the `R_cal` correction).

For a point scatterer at range `R` (one-way, including `R_cal`) the profile
peaks at `R` with phase `4 * pi * f_m * R / c`, where
`f_m = f0 + mu * (Ng + (Nu - 1) / 2) / fs` is the sweep frequency at the
centre of the used part of the ramp. Referencing to the centre makes the
window kernel real, so the phase is constant across the main lobe and
linear interpolation between bins does not disturb it. This holds only if
the ramps are indexed in the direction of increasing frequency; indexing
them the other way conjugates the phase. Ramp direction comes from the
calibration (`first_up`, docs/calibration.md) when available. Otherwise
images are formed under both hypotheses and the one with the higher
sharpness `sum |I|^4 / (sum |I|^2)^2` is kept; the choice is binary and is
recorded with the image.

### 11.3 Image formation: backprojection

For every pixel `(x, y)` on a user-defined grid:

```
R_n(x, y) = ( |pixel - tx_n| + |pixel - rx_n| ) / 2 + R_cal
I(x, y)   = sum_n  p_n( R_n ) * exp( -j * 4 * pi * f_m * R_n / c )
```

`tx_n`, `rx_n` are the transmit and receive antenna phase centres at
position `n` (the two cantennas are side by side; their offsets from the
sled reference are configuration). `p_n(R_n)` is linearly interpolated from
the zero-padded profile. An aperture window weights the sum over `n`;
Hann by default. The cross-range response of an untapered aperture has
-13 dB sidelobes, so on a short rail a strong scatterer spreads across the
image at levels above most of the scene; Hann lowers them to -31 dB at the
cost of a 1.6× wider main lobe.

The image extent starts at a minimum ground range (default 3 m). Returns
closer than that are dominated by the rail, the mount and antenna leakage;
left in the image they set its maximum and push the scene below the
displayed dynamic range. The range axis includes the internal delay
unless `R_cal` is calibrated.

Backprojection is chosen over the range-migration algorithm of the MIT
reference script because it is exact in the near field, accepts unequal
position spacing and bistatic antenna offsets directly, and its cost
(`positions × pixels`) is negligible at this aperture size. It is
implemented as one numba kernel parallel over pixels.

#### Choosing focus and sidelobe suppression

`sar image`, `sar overlay` and `sar demo` accept the same focus controls.
Use `--focus-height Z` to reconstruct a plane at a known height in metres
above ground. The default is rail height for recordings and reflector
height when available for the demo. A single rail does not resolve elevation.

For distant broadside targets, use a matched empty-scene `--reference`
with `sar image` if available. Otherwise try `--background-range R` when
the dominant leakage lies below raw range R metres, including internal
delay. Choose R below the nearest return of interest. This replaces
full mean subtraction with a projection of the aperture mean onto the
low DCT-II modes of the aligned ramp. Mode k corresponds to raw range
`k fs c / (4 Nu mu)` where mu is sweep slope. Only modes at or below R
are subtracted, before windowing. Mode spacing limits selectivity.
Off-grid leakage can extend beyond the cutoff and targets near it can
lose energy. Compare against `--background none` and `--background mean`.

`--range-window` and `--aperture-window` independently accept Hann
(default), `boxcar` (alias `none`), other unparameterised SciPy window
names in lowercase, or `sva` for spatially variant apodization.
For each axis of length N, compute the uniform response U and the
response V weighted by `-cos(2 pi (n - (N-1)/2) / N)`. Select the
minimum-magnitude complex result along the segment from uniform to
cosine-tapered weighting.

```
a = clip(real(U conj(V)) / |V|², 0, 1)   (0 when V = 0)
output = U - a V
```

Range SVA acts per FFT bin before interpolation. Aperture SVA combines
two backprojections per pixel using the full scan's position indices,
including during animation. It costs a second backprojection. SVA can
retain the narrow main lobe of a rectangular window while suppressing
isolated sidelobes. Its nonlinear response can attenuate overlapping
echoes. Use fixed windows for quantitative amplitude comparisons.

### 11.4 Performance

| Quantity | Expression | `L` = 0.85 m, `B` = 100 MHz |
|----------|------------|------|
| Down-range resolution | `c / (2B)` | 1.5 m |
| Cross-range resolution at range `R` | `lam * R / (2L)` | 0.072 × `R` (0.72 m at 10 m) |
| Angular resolution | `lam / (2L)` | 4.1° |
| Positions at `dx = lam_min / 4` | `ceil(L / dx) + 1` | 30 |
| Phase error from ramp misalignment `delta` | `2 * pi * f_b * delta` | 0.03 rad at 48 m for 0.05 sample |

Pixel spacing defaults to half the resolution in each axis, the cross-range
resolution evaluated at a reference range (default: centre of the imaged
ground-range interval) with `L` the extent of the rail positions. Output:
complex image, grid axes, and level in dB relative to the image maximum.

Measured −3 dB widths are the window's own −3 dB width in bins (0.886 for
rectangular, 1.44 for Hann) times `c / (2 * mu * Nu / fs)` down range (the
bandwidth actually used by `Nu` samples) and `lam_m * R / (2 * P * dx)`
across, with `lam_m = c / f_m` and `P` positions at spacing `dx`.
Grating lobes of a broadside scatterer appear at `sin(theta_g) = m * lam_m /
(2 * dx)` (two-way path: phase step `4*pi*dx*sin(theta)/lam` per position).

## 12. Verification

A synthetic source generates captures from the model of §3: a list of
scatterers (position or range, speed, amplitude), radar position, triangle or CW `f_tx(t)` with arbitrary
sweep phase and optional additive Gaussian noise, quantised to 16-bit codes
exactly as the device returns them. The same source backs the simulated
device used by the protocol tests.

| Property tested | Expected result |
|-----------------|-----------------|
| Code-to-volt conversion | code 0 → -2.5 V, 65535 → +2.5 V |
| Level calibration | full-scale bin-centred sine → 0 dBFS for every supported window |
| Sweep segmentation | recovered turnaround within 0.5 sample of the generated sweep phase for every phase offset in `[0, 2*Nr)`; `J = 1` for noiseless static scenes |
| Range axis | single static scatterer at `R` → interpolated peak within one padded bin of `R` |
| Resolution | two equal scatterers separated by `2 * c / (2B)` resolved, separated by `0.5 * c / (2B)` not resolved (rectangular window) |
| Two-pulse canceller (same capture) | static scatterer suppressed to the quantisation floor; mover at `v = lam / (8T)` passes with gain 2 |
| CW Doppler | scatterer at speed `v` → peak at `2v / lam` |
| Range–Doppler | scatterer at (`R`, `v`), `|v| < lam / (8T)` → peak at the corresponding cell |
| CFAR | on noise-only input the measured false-alarm rate matches `Pfa` within the binomial confidence interval of the trial count |
| Vendor-equivalent spectrum | matches a direct evaluation of the vendor formula on the same input |
| SAR point response | synthetic scatterer at `(x, y)` scanned over `L` → image peak within half a resolution cell; -3 dB widths equal `c / (2B)` and `lam * R / (2L)` times the broadening factor of the windows used |
| SAR ramp direction | sharpness test selects the generated direction for every sweep phase offset |
| SAR aperture taper | cross-range peak sidelobe level of a point target equals that of the aperture window (-13.3 dB rectangular, -31.5 dB Hann) |
| SAR change image | scan with an added point target minus the scan without it → peak within half a resolution cell of the added target; unchanged scatterers suppressed by more than 20 dB |
| SAR sampling | grating lobes absent at `dx = lam_min / 4`, present at the predicted angle for `dx = lam` |

Recordings from the real board (gitignored `artifacts/`) are used for the
hardware-dependent items: `Ng`, `R_cal`, confirmation of the segmentation
source, and a SAR scan of a single strong reflector at a surveyed position.
