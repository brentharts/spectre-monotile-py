# ------------------------------------------------------ curved spectre monotile
#
#   make               list the targets (same as `make help`)
#   make test          self tests: bezierpy.py, spectre_operator.py, spectre_fields.py, spectre_fem.py, spectre_curvature.py, spectre_optimize.py,
#                      spectre_patch.py, spectre_diffract.py,
#                      spectre_fractal.py, spectre_cosmology.py, chair44_unfold.py, chair44_slice.py, chair44_compare.py
#   make verify        check the symbolic (SymPy) curves against spectre.py
#   make check         test + verify
#   make figures       rebuild every figure in figures/
#   make pdf           build/symspectre.pdf (symbolic LaTeX document, needs pdflatex)
#   make numbers       compute the numbers quoted in quantgrav.tex -> build/quantgrav_numbers.tex (about 20 s)
#   make quantgrav     numbers + build/quantgrav.pdf (needs latexmk and pdflatex)
#   make quantgravedit numbers + build/quantgravedit.pdf, the short focused paper
#   make moving        build/quantgrav_moving_curvature.pdf (latexmk only)
#   make beyond        build/beyond_chair44.pdf, the paper of research/toymodel_v17 (latexmk only)
#   make reduction     build/quantgrav_reduction.pdf, the draft paper of research/toymodel_v18 (latexmk only)
#   make reduction-final build/quantgrav_reduction_final.pdf, the final version of that paper (latexmk only)
#   make reduction-figures rebuild its figures in research/toymodel_v18/figures
#   make reduction-test run the checks of every research/toymodel_v18 module (about 45 minutes)
#   make initial       build/quantgrav_initial_state.pdf, the paper of research/toymodel_v20 (latexmk only)
#   make lapse         build/quantgrav_lapse.pdf, the second paper of research/toymodel_v20 (latexmk only)
#   make initial-test  run the checks of every research/toymodel_v20 module (about 30 minutes; t20_relative.py needs mpmath)
#   make initial-figures rebuild the figures of both research/toymodel_v20 papers in research/toymodel_v20/figures
#   make edit          build/quantgravedit.pdf only, reusing existing build/quantgrav_numbers.tex (seconds)
#   make show          open the interactive per-edge variations window
#   make show-fields   open the interactive distance-field window
#   make show-fem      open the interactive finite-element window (torsion, modes, heat)
#   make show-curvature open the interactive curvature window (comb, turning function)
#   make show-optimize open the interactive sensitivity / optimisation window
#   make show-patch    open the interactive patch / tiling-condition window
#   make show-diffract open the interactive form factor / diffraction window
#   make show-fractal  open the interactive fractal analysis window
#   make all           check + figures + pdf
#   make install       pip install -r requirements.txt
#   make install-min   pip install only numpy, scipy, matplotlib and sympy
#   make clean         remove build/ and Python caches
#
# The `bezier` package is optional: without it spectre.py falls back to the
# pure-Python bezierpy.py, so `make install-min` is enough for everything here.

PYTHON ?= python3

FIGDIR := figures
BUILD  := build
VARIATIONS_PNG := $(FIGDIR)/spectre_operator_variations.png
FIELDS_PNG     := $(FIGDIR)/spectre_distance_fields.png
FEM_PNG        := $(FIGDIR)/spectre_fem_fields.png
CURVATURE_PNG  := $(FIGDIR)/spectre_curvature.png
OPTIMIZE_PNG   := $(FIGDIR)/spectre_optimize.png
PATCH_PNG      := $(FIGDIR)/spectre_patch.png
DIFFRACT_PNG   := $(FIGDIR)/spectre_diffract.png
FRACTAL_PNG    := $(FIGDIR)/spectre_fractal.png
COSMOLOGY_PNG  := $(FIGDIR)/spectre_cosmology.png
UNFOLD_PNG     := $(FIGDIR)/chair44_unfold.png
SLICE_PNG      := $(FIGDIR)/chair44_slice.png
COMPARE_PNG    := $(FIGDIR)/chair44_compare.png

.DEFAULT_GOAL := help
.PHONY: help all check test verify figures pdf numbers quantgrav repro quantgravedit edit quantgravalt alt bits bit short moving beyond beyond-figures reduction reduction-final reduction-figures reduction-test initial lapse initial-test initial-figures show show-fields show-fem show-curvature show-optimize show-patch show-diffract show-fractal install install-min clean

help:  ## list the targets
	@grep -hE '^[a-zA-Z_-]+:.*## ' $(MAKEFILE_LIST) | \
		awk 'BEGIN {FS = ":.*## "} {printf "  make %-12s %s\n", $$1, $$2}'

all: check figures pdf  ## check + figures + pdf

check: test verify  ## test + verify

test:  ## run the self tests (bezierpy, spectre_operator, spectre_fields, spectre_fem, spectre_curvature, spectre_optimize, spectre_patch, spectre_diffract, spectre_fractal, chair44_unfold, chair44_slice, chair44_compare, prime_sieve, prime_diffract, prime_zeta, spectre_colors, spectre_frobenius; spectre_colors needs python-sat)
	$(PYTHON) bezierpy.py
	$(PYTHON) spectre_operator.py --tests-only
	$(PYTHON) spectre_fields.py --tests-only
	$(PYTHON) spectre_fem.py --tests-only
	$(PYTHON) spectre_curvature.py --tests-only
	$(PYTHON) spectre_optimize.py --tests-only
	$(PYTHON) spectre_patch.py --tests-only
	$(PYTHON) spectre_diffract.py --tests-only
	$(PYTHON) spectre_fractal.py --tests-only
	$(PYTHON) spectre_cosmology.py --tests-only
	$(PYTHON) chair44_unfold.py --tests-only
	$(PYTHON) chair44_slice.py --tests-only
	$(PYTHON) chair44_compare.py --tests-only
	$(PYTHON) chair44_diffraction.py --tests-only
	$(PYTHON) spectre_orient.py --tests-only
	$(PYTHON) orientation_spectra.py --tests-only
	$(PYTHON) hyperuniformity.py --tests-only
	$(PYTHON) contact_operators.py --tests-only
	$(PYTHON) lift4d.py --tests-only
	$(PYTHON) lift4d_matrix.py --tests-only
	$(PYTHON) prime_sieve.py --tests-only
	$(PYTHON) prime_diffract.py --tests-only
	$(PYTHON) prime_zeta.py --tests-only
	$(PYTHON) spectre_colors.py --tests-only
	$(PYTHON) spectre_frobenius.py --tests-only

verify:  ## symbolic (SymPy) curves vs the numeric spectre.py
	$(PYTHON) symspectre.py --verify --no-pdf --outdir $(BUILD)

figures:  ## rebuild every figure in figures/
	$(PYTHON) spectre_operator.py --skip-tests --no-show --save $(VARIATIONS_PNG)
	$(PYTHON) spectre_fields.py --skip-tests --no-show --save $(FIELDS_PNG)
	$(PYTHON) spectre_fem.py --skip-tests --no-show --save $(FEM_PNG)
	$(PYTHON) spectre_curvature.py --skip-tests --no-show --save $(CURVATURE_PNG)
	$(PYTHON) spectre_optimize.py --skip-tests --no-show --save $(OPTIMIZE_PNG)
	$(PYTHON) spectre_patch.py --skip-tests --no-show --save $(PATCH_PNG)
	$(PYTHON) spectre_diffract.py --skip-tests --no-show --save $(DIFFRACT_PNG)
	$(PYTHON) spectre_fractal.py --skip-tests --no-show --save $(FRACTAL_PNG)
	$(PYTHON) spectre_cosmology.py --skip-tests --no-show --save $(COSMOLOGY_PNG)
	$(PYTHON) chair44_unfold.py --survey 3000 --png $(UNFOLD_PNG)
	$(PYTHON) chair44_slice.py --png $(SLICE_PNG)
	$(PYTHON) chair44_compare.py --png $(COMPARE_PNG)
	$(PYTHON) lift4d.py --png $(FIGDIR)/lift4d.png
	$(PYTHON) prime_sieve.py --skip-tests --no-show --save $(FIGDIR)/prime_sieve.png
	$(PYTHON) prime_sieve.py --skip-tests --no-show --n 50 --sqrt-cutoff --save $(FIGDIR)/prime_sieve_50.png
	$(PYTHON) prime_diffract.py --skip-tests --no-show --save $(FIGDIR)/prime_diffract.png
	$(PYTHON) prime_zeta.py --skip-tests --no-show --save $(FIGDIR)/prime_zeta.png
	$(PYTHON) spectre_colors.py --skip-tests --no-show --save $(FIGDIR)/spectre_colors.png
	$(PYTHON) spectre_frobenius.py --skip-tests --no-show --save $(FIGDIR)/spectre_frobenius.png

pdf:  ## build/symspectre.pdf, the symbolic LaTeX document (needs pdflatex)
	$(PYTHON) symspectre.py --outdir $(BUILD)

repro:  ## everything from scratch: clone the other repositories, tests, figures, numbers, paper (python3 repo_paper.py all; see REPRODUCE.md)
	$(PYTHON) repo_paper.py all

numbers:  ## compute the numbers quoted in quantgrav.tex into build/quantgrav_numbers.tex
	$(PYTHON) models/paper_numbers.py

quantgrav: numbers  ## build/quantgrav.pdf, the working draft of the paper (needs latexmk)
	latexmk -pdf -f -interaction=nonstopmode -outdir=$(BUILD) quantgrav.tex

quantgravedit: numbers  ## build/quantgravedit.pdf, the short focused paper (numbers + latexmk)
	latexmk -pdf -f -interaction=nonstopmode -outdir=$(BUILD) quantgravedit.tex

edit:  ## quick rebuild of build/quantgravedit.pdf, reusing the numbers file (runs make numbers only if it is missing)
	@test -f $(BUILD)/quantgrav_numbers.tex || $(MAKE) numbers
	latexmk -pdf -f -interaction=nonstopmode -outdir=$(BUILD) quantgravedit.tex

quantgravalt: numbers  ## build/quantgravalt.pdf, the concise version (numbers + latexmk)
	latexmk -pdf -f -interaction=nonstopmode -outdir=$(BUILD) quantgravalt.tex

alt:  ## quick rebuild of build/quantgravalt.pdf, reusing the numbers file
	@test -f $(BUILD)/quantgrav_numbers.tex || $(MAKE) numbers
	latexmk -pdf -f -interaction=nonstopmode -outdir=$(BUILD) quantgravalt.tex

bits:  ## build/quantgravbits.pdf, the concise quantum-gravity paper (latexmk only; needs no numbers file)
	latexmk -pdf -f -interaction=nonstopmode -outdir=$(BUILD) quantgravbits.tex

bit:
	latexmk -pdf -f -interaction=nonstopmode -outdir=$(BUILD) quantgravbits_arealaw.tex

short:
	latexmk -pdf -f -interaction=nonstopmode -outdir=$(BUILD) quantgravbits_arealaw_short.tex

moving:  ## build/quantgrav_moving_curvature.pdf, moving curvature and the track to 3+1 (latexmk only)
	latexmk -pdf -f -interaction=nonstopmode -outdir=$(BUILD) quantgrav_moving_curvature.tex

beyond:  ## build/beyond_chair44.pdf, the chair in four dimensions, staircases and the engine's sectors (latexmk only; reads research/toymodel_v17/figures)
	latexmk -pdf -f -interaction=nonstopmode -outdir=$(BUILD) beyond_chair44.tex

beyond-figures:  ## rebuild research/toymodel_v17/figures/*.png from the results files (needs matplotlib)
	cd research/toymodel_v17 && $(PYTHON) figures_v17.py

reduction:  ## build/quantgrav_reduction.pdf, gravity brought into quantum theory: equivalence, reduction, and friction from a late field (latexmk; figures from research/toymodel_v18/figures)
	latexmk -pdf -f -interaction=nonstopmode -outdir=$(BUILD) quantgrav_reduction.tex

reduction-final:  ## build/quantgrav_reduction_final.pdf, the final version: conventions and observables, comparisons checked against the primary texts, and what is model-dependent (latexmk; figures from research/toymodel_v18/figures)
	latexmk -pdf -f -interaction=nonstopmode -outdir=$(BUILD) quantgrav_reduction_final.tex

initial:  ## build/quantgrav_initial_state.pdf, events that fix the initial state: Born's rule as counting, and a monotile tiling as the end of forming (latexmk; figures from make initial-figures)
	latexmk -pdf -f -interaction=nonstopmode -outdir=$(BUILD) quantgrav_initial_state.tex

lapse:  ## build/quantgrav_lapse.pdf, the kinematics of a lapse from a model of events: area law, modular temperature, relative entropy and back-reaction on a lattice (latexmk; figures from make initial-figures)
	latexmk -pdf -f -interaction=nonstopmode -outdir=$(BUILD) quantgrav_lapse.tex

initial-test:  ## run the checks behind quantgrav_initial_state.tex and quantgrav_lapse.tex: every research/toymodel_v20/t20_*.py with --tests-only (about 30 minutes; t20_relative.py needs mpmath)
	cd research/toymodel_v20 && for f in t20_*.py; do [ $$f = t20_figures.py ] && continue; echo "== $$f"; $(PYTHON) $$f --tests-only || exit 1; done

initial-figures:  ## rebuild research/toymodel_v20/figures/*.png, the figures of quantgrav_initial_state.tex and quantgrav_lapse.tex, from the results files (needs matplotlib)
	cd research/toymodel_v20 && $(PYTHON) t20_figures.py

reduction-figures:  ## rebuild research/toymodel_v18/figures/*.png from the results files (needs matplotlib)
	cd research/toymodel_v18 && $(PYTHON) t18_figures.py

reduction-test:  ## run the checks behind quantgrav_reduction.tex and quantgrav_reduction_final.tex: every research/toymodel_v18/t18_*.py with --tests-only except the figure script (about 45 minutes)
	cd research/toymodel_v18 && for f in t18_*.py; do [ $$f = t18_figures.py ] && continue; echo "== $$f"; $(PYTHON) $$f --tests-only || exit 1; done

show:  ## run the tests, then open the interactive per-edge variations window
	$(PYTHON) spectre_operator.py

show-fields:  ## run the tests, then open the interactive distance-field window
	$(PYTHON) spectre_fields.py

show-fem:  ## run the tests, then open the interactive finite-element window
	$(PYTHON) spectre_fem.py

show-curvature:  ## run the tests, then open the interactive curvature window
	$(PYTHON) spectre_curvature.py

show-optimize:  ## run the tests, then open the interactive sensitivity / optimisation window
	$(PYTHON) spectre_optimize.py

show-patch:  ## run the tests, then open the interactive patch window
	$(PYTHON) spectre_patch.py

show-diffract:  ## run the tests, then open the interactive diffraction window
	$(PYTHON) spectre_diffract.py

show-fractal:  ## run the tests, then open the interactive fractal analysis window
	$(PYTHON) spectre_fractal.py

install:  ## pip install -r requirements.txt
	$(PYTHON) -m pip install -r requirements.txt

install-min:  ## pip install numpy scipy matplotlib sympy (bezier not needed)
	$(PYTHON) -m pip install numpy scipy matplotlib sympy

clean:  ## remove build/ and Python caches
	rm -rf $(BUILD) __pycache__
