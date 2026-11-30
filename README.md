# Plating-aware fast charging of Li-ion cells with a physics-based model

A Python study of model-based fast charging: instead of following a fixed current profile (CC-CV) or an SOC/temperature lookup table, the charger controls the current from the cell's internal electrochemical state, keeping the anode away from the lithium-plating condition.

Built with [PyBaMM](https://pybamm.org) (Doyle-Fuller-Newman model with
lithium plating and lumped thermal dynamics), using the public `OKane2022`
parameter set (LG M50 21700, NMC811 / graphite-SiOx, 5 Ah).

![Trade-off between charge time and lithium plating](results/tradeoff_time_vs_plating.png)

## Why this problem

Fast charging is limited by lithium plating, accelerating SEI growth, capacity fade, and thermal pre-conditioning systems that increase the cost and complexity of the systems. Above a certain current, the anode surface potential falls below 0 V vs Li/Li+ near the separator, and metallic lithium deposits instead of intercalating. This causes capacity loss, resistance growth and, in the worst case, a safety risk. Plating risk depends on temperature, SOC and cell age. A fixed protocol has to be tuned conservatively for the worst case, or it plates when conditions are worse than expected (for example, a cold cell).

**Hypothesis:** if the charger regulates the anode potential directly, it can charge faster for the same amount of plating, or plate less in the same time, and it adapts to temperature without needing a lookup table.

## Method

| Component | Implementation |
|---|---|
| Plant ("real cell") | PyBaMM DFN + partially reversible lithium plating + lumped thermal model, `OKane2022` parameters, effective cooling h = 100 W m⁻² K⁻¹ |
| Baselines | CC-CV at 0.5C to 3C; a step-down lookup table (3C → 2C → 1.5C → CV) |
| Model-based controller | Integral control on the most restrictive of three constraints: anode potential at the separator ≥ margin, V ≤ 4.2 V, T ≤ 45 °C. Current slew-rate limited, 5 s control period, max 3C |
| Task | Charge 10 % → 80 % SOC at 25 °C and 5 °C ambient |
| Metrics | Time to 80 %, lithium plated during the charge (% of capacity), minimum anode potential, time spent below 0 V vs Li/Li+, peak temperature |

The control law (see [`src/fastcharge/controller.py`](src/fastcharge/controller.py)):

```
dI/dt = min( K_eta·(eta_sep − eta_ref),  K_V·(V_max − V),  K_T·(T_max − T) ),   0 ≤ I ≤ I_max
```

`eta_ref` (the plating margin) is the single tuning knob that trades speed
against plating.

## Results

All numbers are from [`results/results.csv`](results/results.csv).

**25 °C ambient**

| Protocol | Time 10→80 % [min] | Li plated [% cap.] | Time below 0 V [min] |
|---|---|---|---|
| CC-CV 1C | 43.9 | 0.69 | 7.4 |
| **Model-based, 20 mV margin** | **43.8** | **0.58** | **0.0** |
| CC-CV 0.75C | 56.4 | 0.61 | 0.1 |
| **Model-based, 35 mV margin** | **53.3** | **0.47** | **0.0** |
| CC-CV 0.5C | 84.1 | 0.46 | 0.0 |
| **Model-based, 50 mV margin** | **67.3** | **0.36** | **0.0** |
| Step-down table 3C/2C/1.5C | 27.2 | 0.85 | 21.2 |

**5 °C ambient**

| Protocol | Time 10→80 % [min] | Li plated [% cap.] | Time below 0 V [min] |
|---|---|---|---|
| Step-down table (same table as at 25 °C) | 47.9 | 1.95 | 40.3 |
| CC-CV 0.5C | 87.3 | 1.31 | 19.8 |
| **Model-based, 0 mV margin** | **69.7** | **1.31** | (tracks 0 V) |
| **Model-based, 10 mV margin** | **78.9** | **1.10** | **0.2** |

**Key findings**

1. **The model-based controller gives a better trade-off than CC-CV at every
   operating point tested.** At 25 °C, it matches the time of 1C CC-CV with about
   16 % less plating and no time in the plating regime. At the same plating level,
   it is about 20 % faster than 0.5C CC-CV, and it also plates about 22 % less.
2. **It adapts to temperature with no retuning.** At 5 °C the same lookup table
   spends 40 min below the plating threshold and plates about 1.8× more than the
   model-based controller at a 10 mV margin. The controller automatically
   reduces current in the cold, without needing a temperature-indexed table.
3. **The current profile it produces looks physical:** a high current while the anode
   has headroom at low SOC, then a smooth taper as the anode surface saturates.
   It shows up as a "learned" multi-stage profile, but it comes from the physics.

![Time series at 5 °C](results/timeseries_5C.png)

See also [`results/timeseries_25C.png`](results/timeseries_25C.png).

## Limitations (what this version does *not* show yet)

- **Oracle state.** The controller reads the anode potential directly from the
  DFN plant. A real BMS cannot measure it, so it must be estimated (see roadmap).
- **Single charge, fresh cell.** There is no multi-cycle ageing yet. The plating metric
  is the lithium plated in one charge under a partially reversible plating model,
  and it includes lithium that could later strip back.
- **Kinetic plating model.** Plating in this model has no hard 0 V threshold
  (Butler-Volmer kinetics), so some plating occurs even at small positive anode
  potentials. That is why plating is never exactly zero and why the margin is a
  real trade-off.
- **One parameter set, lumped thermal model, simulation only.** There is no
  experimental (battery-in-the-loop) validation yet.

## Roadmap

- [x] **v1** DFN plant, baselines, plating-aware closed-loop controller, trade-off study
- [ ] **v2** Replace the oracle with a **reduced-order model (SPMe) + Extended
      Kalman Filter** that estimates the anode potential from V, I and T, then
      quantify the safety margin needed to cover the estimation error
- [ ] **v3** **Data-driven correction:** an ML model learns the residual between
      the SPMe and the DFN to tighten the estimate
- [ ] **v4** **Multi-cycle ageing** (SEI and plating) to compare capacity fade over
      hundreds of fast charges, and adaptation as the cell ages
- [ ] **v5** Parameter identification from cycling data with
      [PyBOP](https://github.com/pybop-team/PyBOP)

## Run it

```bash
python -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python scripts/run_study.py     # about 10 min on a laptop; writes results/
```

## Repository layout

```
src/fastcharge/common.py      model, parameters, metrics
src/fastcharge/protocols.py   CC-CV and step-down table baselines
src/fastcharge/controller.py  plating-aware closed-loop charging controller
scripts/run_study.py          full comparison, CSV and figures
results/                      outputs used in this README
```

## Author

**Dr Maria A. Sandoval**, Chemical & Process Engineer (PhD in advanced materials and electrochemical process engineering systems). [Google Scholar](https://scholar.google.com/citations?user=eYOMuGMAAAAJ)

## References

- Doyle, Fuller & Newman (1993), *J. Electrochem. Soc.* 140, 1526. The DFN model.
- O'Kane et al. (2022), *Phys. Chem. Chem. Phys.* 24, 7909. Lithium-ion battery
  degradation: how to model it (the source of the parameter set and plating model).
- Sulzer et al. (2021), *J. Open Res. Softw.* 9(1), 14. PyBaMM.
