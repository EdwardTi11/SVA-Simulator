### December 7, 2026 — Streamlit Dark Mode & Charting
* **Tool:** ChatGPT
* **What I asked for:** Add dark mode styling and Altair charts to `sim.py`.
* **What I kept:** The Altair charting integration (`83a1285`).
* **What I rejected/changed:** Removed all custom dark mode CSS/styling code (`aa16818`) after learning Streamlit natively supports dark mode via built-in theming (`theme="streamlit"`). Custom CSS added unnecessary complexity and risked breaking across Streamlit versions.

### December 8, 2026 — Pytest Code
* **Tool:** Gemini
* **What I asked for:** Writing unit tests to `math_model.py`.
* **What I kept:** Kept the unit test code as it is.
* **What I changed:** Changed the import path for `math_model.py` to be src.math_model and configured `pyproject.toml` to add `pythonpath = ["."]` so pytest can access `math_model.py`.

### December 8, 2026 — Resolve failures brought by Pytest
* **Tool:** Gemini
* **What I asked for:** Resolve the `np.gradient` division-by-zero error and test failures reported by `pytest`.
* **What I kept:** Kept the `fit_sva_from_physics` gradient and `NaN` sanitization fix, which resolved the `LinAlgError` and `np.gradient` warnings.
* **What I changed:** Relaxed the `RMSE` (and final-position tolerance) in `test_simulate_sva_pid_tracks_target` to match realistic tracking behavior for `kI=0`.

### December 10, 2026 - Refactor code to utilize mechanisms
* **Tool:** Gemini
* **What I asked for:** Align math calculations with real code from mechanisms.
* **What I kept:** Kept the code for `control.py`, `physics.py`, and `sysid.py`.
* **What I changed:** Changed the folder from math to controls to prevent colliding with Python's built-in `math` module. Also removed NEO and Falcon 500 motors, as they are not as used as much as Kraken X60 in MorTorq Robotics. Also added `filter_mode=None` to ensure that the user doesn't accidently break the UI by typing in something that is not in the above dropbox.

### December 11, 2026 - Resolve oscillation UI in the code
* **Tool:** GitHub Copilot (GPT-6 Luna)
* **What I asked for:** Fix the mathematical calculations to ensure that the graph output doesn't oscillate or give out an error.
* **What I kept:** Kept the code for `physics.py`, and also the edge-case arm test.
* **What was solved:** Breaking the simulation step into smaller substeps keeps the math smooth and prevents the mechanism from blowing up or oscillating when changing fast, while friction checks keep it from jittering when stopped.

### December 11, 2026 - Simplify code base
* **Tool:** GitHub Copilot (MAI-code-2-flash)
* **What I asked for:** Uses the code-simplifier skill made by Anthropic to ensure simplicity of the codebase
* **What I kept:** Kept the code for `control.py` and `sysid.py`.
* **What I changed:** Removed the changes to `plot_graph.py`.

### December 11, 2026 — Docstrings and Inline Comments
* **Tool:** Gemini
* **What I asked for:** Add comments and docstrings to `control.py`, `physics.py`, `sysid.py`, and `tests/test_math.py`.
* **What I kept:** Kept clear function docstrings and comments explaining key physics, numerical stability (such as sub-stepping, zero-order hold discretization, anti-windup, and least-squares scaling), and test assertions.
* **What I changed/rejected:** Reviewed and edited wording to match my own understanding and make sure I can explain every commented line during code review.
