PYTHON ?= python

.PHONY: test
test:
	$(PYTHON) scripts/test_offline.py

BUNDLE_ROOT ?= dist/lite2-bundles

.PHONY: bundle
bundle:
	$(PYTHON) lite2_sim/tools/packaging/build_lite2_deployment.py --output "$(BUNDLE_ROOT)/navigation"
	$(PYTHON) lite2_sim/tools/packaging/build_onboard_shadow_bundle.py --output "$(BUNDLE_ROOT)/shadow"
	$(PYTHON) lite2_sim/tools/packaging/build_rescue_vision_bundle.py "$(BUNDLE_ROOT)/rescue-vision.zip"
