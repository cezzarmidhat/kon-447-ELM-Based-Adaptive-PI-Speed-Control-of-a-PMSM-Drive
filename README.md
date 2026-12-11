# kon-447-ELM-Based-Adaptive-PI-Speed-Control-of-a-PMSM-Drive

KON 447E Data Driven Control Systems, ITU, term project.
**ELM-Based Adaptive PI Speed Control of a PMSM Drive: Comparison with a Fixed-Gain PI Controller.**
ELM = Extreme Learning Machine.

A 255-CZI48-100 PMSM (48 V, 3300 rpm) is simulated in the dq frame with RK4. A cascaded FOC (dq current PI, speed PI) is used with a fixed-gain speed PI and with an adaptive one. In the adaptive one, the gains are updated online with the sensitivity ∂ω(k+1)/∂iq_ref(k) of an offline-trained ELM. The ELM weights stay fixed. The online update of the ELM itself (OS-ELM) is implemented in `elm/oselm_update.m` but not used.

## Requirements

- MATLAB R2026a (26.1), base MATLAB only. No toolboxes, no Simulink. Tested with `matlab -batch`.
- Report: pdfLaTeX + BibTeX (MiKTeX was used), packages listed in `docs/report.tex`.
- Slides: not prepared yet. There is no slide file or slide script in the repository.

## Running

From the project root in MATLAB:

```matlab
run_all            % all steps, about 8 min (the animation takes most of it)
```

or step by step. Each step reads the previous step's files:

| Step | Script | Reads | Writes |
| --- | --- | --- | --- |
| 1 | `main_step1_baseline` | – | `results/baseline.mat`, `results/metrics/voltage_check.csv` |
| 2 | `main_step2_data` | – | `data/ident_data.mat` |
| 3 | `main_step3_train_elm` | `data/ident_data.mat` | `results/elm_model.mat`, `results/metrics/elm_selection.csv`, `prediction_test.csv`, `jacobian_check.csv` |
| 4 | `main_step4_scenarios` | `results/elm_model.mat` (+ step 1, 3 MAT files for the tables) | `results/scenario_results.mat`, `results/metrics/*.csv`, `results/metrics/*.tex` |
| 5 | `main_step5_animate` | `results/scenario_results.mat` | `results/animation/*` |
| 4b (supplementary, not in `run_all`) | `main_step4b_g0` | `results/elm_model.mat`, `results/scenario_results.mat` (`A`, `G0`, `Aa`) | `results/g0_results.mat`, `results/metrics/g0_comparison.csv`, `g0_checks.csv`, `table_g0.tex` |

`main_step4b_g0` repeats the adaptive PI on S1–S6 with the ELM sensitivity G(k) and with the constant G0 in the gain update (saved G0 and adaptation settings, same ELM-based hold rule in both arms). It also checks that the ELM arm reproduces the saved results and recomputes every hold code and gain step from the logs (`g0_checks.csv`). Run it after step 4.

`test_compute_metrics` runs three synthetic cases for the settling and load-recovery windows (settles, never settles, leaves the band at the last sample) and returns a table; pass `@compute_metrics` or another metrics function.

To rebuild the PNG figures from the saved MAT files without simulating again, run `make_figures`. For the report tables alone, run `write_report_tables(project_paths())`. For the animation alone, run `main_step5_animate`.

Output folders are created when needed. To write all outputs to another folder (for example for a clean test run), set an environment variable before starting MATLAB: `KON447_OUT=<folder>`. Without it, outputs go to `data/` and `results/` in the project root.

All runs are deterministic: the random seeds are fixed in `main_step2_data.m` (101–104, 201–202, 301–303), `main_step3_train_elm.m` (7) and `sim/scenarios.m` (noise seed 505).

## Source files

| Folder | Files |
| --- | --- |
| `model/` | `params_pmsm.m` (motor parameters, limits, timing), `pmsm_dq.m`, `rk4_step.m`. Present in the first draft (commit 4fc75fd) and unchanged since. `rk4_step.asv` is a MATLAB autosave and is not used. |
| `control/` | `controller_params.m`, `current_pi.m`, `speed_pi.m`, `adaptive_gains.m` |
| `sim/` | `simulate_closed_loop.m` (one loop for both controllers), `scenarios.m` (tuning and test sets), `gen_excitation.m` |
| `elm/` | `build_regressors.m`, `normalize_fit.m`, `normalize_apply.m`, `elm_train.m`, `elm_predict.m`, `elm_jacobian.m`, `oselm_update.m` (not used) |
| `eval/` | `eval_prediction.m`, `compute_metrics.m`, `write_report_tables.m`, `test_compute_metrics.m` |
| `viz/` | `plot_results.m` (all figures), `animate_pmsm.m` |
| root | `main_step1..5`, `main_step4b_g0.m`, `run_all.m`, `make_figures.m`, `project_paths.m` |

## Figures, animation and their sources

| Output | Script | MAT file / field | MATLAB function |
| --- | --- | --- | --- |
| `results/figures/fig_foc_block_diagram.png` | step 1, `make_figures` | – | `plot_results('foc_diagram')` |
| `results/figures/fig_baseline_nominal.png` | step 1, `make_figures` | `baseline.mat` / `L` | `plot_results('baseline')` |
| `results/figures/fig_ident_data.png` | step 2, `make_figures` | `ident_data.mat` / `runs` | `plot_results('ident_data')` |
| `results/figures/fig_elm_selection.png` | step 3, `make_figures` | `elm_model.mat` / `SEL` | `plot_results('elm_selection')` |
| `results/figures/fig_pred_test.png` | step 3, `make_figures` | `elm_model.mat` / `pred` | `plot_results('pred_test')` |
| `results/figures/fig_jacobian_check.png` | step 3, `make_figures` | `elm_model.mat` / `jc`, `pc` | `plot_results('jacobian_check')` |
| `results/figures/fig_scen_<name>.png` (6) | step 4, `make_figures` | `scenario_results.mat` / `F(i)`, `Aa(i)` | `plot_results('scenario')` |
| `results/figures/fig_load_zoom.png` | step 4, `make_figures` | `scenario_results.mat` / `F(2)`, `Aa(2)` | `plot_results('load_zoom')` |
| `results/figures/fig_metrics_summary.png` | step 4, `make_figures` | `scenario_results.mat` / `MT` | `plot_results('summary')` |
| `results/animation/pmsm_S3_fixed_vs_adaptive.mp4` | step 5 | `scenario_results.mat` / `F(3)`, `Aa(3)` | `animate_pmsm` |
| `results/animation/pmsm_S3_fixed_vs_adaptive.gif` (0.6–1.6 s) | step 5 | same | `animate_pmsm` |
| `results/animation/frame_t0300ms.png`, `frame_t0750ms.png`, `frame_t1350ms.png`, `frame_t2400ms.png` | step 5 | same | `animate_pmsm` |

The animation plays 16× slower than real time: one frame per 2.5 ms of simulated time, at 25 fps. The rotor angle is the simulated θ_m.

## Report

```
cd docs
latexmk -pdf report.tex          # or: pdflatex, bibtex, pdflatex, pdflatex
```

`report.tex` reads figures from `../results/figures` and `../results/animation`, and tables from `../results/metrics` (including `table_g0.tex`, written by `main_step4b_g0`). Run the MATLAB steps first. The compiled PDF is not in the repository.

## Deliverables

| Item | File |
| --- | --- |
| Report | `docs/report.tex`, `docs/references.bib`. The PDF is built with the command above; it is not in the repository yet. |
| Original Word draft (kept unchanged) | `docs/KON_447E_Term_Project_Report_Template_2.docx` |
| Presentation | Not prepared yet. |
| MATLAB source | folders above |
| Data and parameters | `data/ident_data.mat`, `model/params_pmsm.m`, `control/controller_params.m`, `results/*.mat` |
| Animation | `results/animation/` |
| Metrics | `results/metrics/*.csv` |
| Review notes and prompt log | `docs/teknik_inceleme.pdf`, `docs/teknik_inceleme_2.pdf`, `docs/ai_prompt_log.md` |
| Contribution record, AI declaration | report sections 9 and 10. **To be completed by the team.** |

Note: `.gitignore` excludes `data/` and `results/`, so these generated files are not in the git repository. Run `run_all` to recreate them, or add them to the submission archive by hand.

## Open items for the team

- Student IDs of Ömer Eren Yüksel and Mithat Can Çamur. Kaan Emre Esen's ID (040210608) is copied from the Word draft and needs to be confirmed.
- Individual contribution table (report section 9).
- AI use declaration (report section 10). The assignment does not allow AI-written code, and this has to be cleared with the instructor.
