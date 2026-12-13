# The profile selects both the controller model and the Bitcraze board.
ifneq ($(filter cload,$(MAKECMDGOALS)),)
ifndef PROFILE
$(error Specify PROFILE explicitly for cload so it cannot silently select a different aircraft)
endif
endif
PROFILE ?= brushless-lab
override profiles := brushed brushless brushless-lab custom
ifneq ($(words $(PROFILE)),1)
$(error Choose one PROFILE from: $(profiles))
endif
ifneq ($(PROFILE),$(filter $(profiles),$(PROFILE)))
$(error Unknown PROFILE '$(PROFILE)'. Choose one of: $(profiles))
endif

fw := $(abspath ../../crazyflie-firmware)
model := $(CURDIR)/profiles/$(PROFILE)
header := $(model)/tinympc_generated_params.h
ifeq ($(wildcard $(fw)/configs/cf21bl_defconfig),)
$(error Missing Bitcraze firmware. Run git submodule update --init --recursive from the repository root)
endif
ifeq ($(wildcard $(header)),)
$(error Missing $(header). Run python3 tools/tinympc_to_crazyflie_adapter.py$(if $(filter-out custom,$(PROFILE)), --profile $(PROFILE)))
endif

# Read the target from the same generated header that the controller includes.
brushless := $(shell awk '$$2 == "TINYMPC_GENERATED_IS_BRUSHLESS" {print $$3}' $(header))
mass := $(shell awk '$$2 == "TINYMPC_GENERATED_MASS_MG" && $$3 ~ /^[0-9]+$$/ {print $$3}' $(header))
ifeq ($(mass),)
$(error Missing vehicle mass in $(header))
endif
ifneq ($(PROFILE),custom)
ifneq ($(brushless),$(if $(filter brushed,$(PROFILE)),0,1))
$(error Motor model in $(header) does not match PROFILE=$(PROFILE))
endif
endif
ifeq ($(brushless),1)
board := cf21bl
platform := CF21BL
board_checks := CONFIG_MOTORS_REQUIRE_ARMING=y CONFIG_MOTORS_ESC_PROTOCOL_DSHOT=y
ifneq ($(PROFILE),brushless-lab)
board_checks += CONFIG_THRUST_BAT_COMPENSATION_MAX_THRUST=200
endif
else ifeq ($(brushless),0)
board := cf2
platform := CF2
board_checks := CONFIG_CRAZYFLIE_LEGACY_PROPELLERS=y
else
$(error Invalid platform in $(header))
endif
# A2R's brushless driver passed the controller's motor ratio through unchanged.
# Use the stock firmware's build option to preserve that behavior for the lab.
ifeq ($(PROFILE),brushless-lab)
EXTRA_CFLAGS += -DTINYMPC_A2R_MOTOR_COMMANDS=1
compensation := n
compensation_check := \# CONFIG_ENABLE_THRUST_BAT_COMPENSATED is not set
else
compensation := y
compensation_check := CONFIG_ENABLE_THRUST_BAT_COMPENSATED=y
endif

# A custom profile can change boards. Never keep both boards' binaries in
# one directory or reuse a different platform's Kconfig state.
override variant := $(if $(filter custom,$(PROFILE)),custom-$(board),$(PROFILE))
override out := $(CURDIR)/build/$(variant)
override app := $(out)/app
defconfig := $(fw)/configs/$(board)_defconfig

EXTRA_CFLAGS += -I$(model) -I$(CURDIR)/src
EXTRA_CFLAGS += -I$(CURDIR)/TinyMPC-ADMM/ext/Eigen -I$(CURDIR)/TinyMPC-ADMM/src
EXTRA_CFLAGS += -I$(CURDIR)/TinyMPC-ADMM/src/tinympc
EXTRA_CFLAGS += -DEIGEN_INITIALIZE_MATRICES_BY_ZERO -DEIGEN_NO_MALLOC -DNDEBUG -Wno-unused-result
fwargs = -C $(fw) KBUILD_OUTPUT=$(out) OOT=$(app) OOT_USES_CXX=1 EXTRA_CFLAGS="$(EXTRA_CFLAGS)"

.PHONY: all clean test prepare check-config cload menuconfig nconfig xconfig gconfig
all: check-config
	@$(MAKE) $(fwargs)
	@test -s "$(out)/$(board).bin"
	@echo "TinyMPC $(PROFILE) firmware: build/$(variant)/$(board).bin"

# Kbuild puts out-of-tree objects next to their sources. Link individual source
# files into a private tree so even simultaneous profiles never share objects.
prepare:
	@echo "TinyMPC profile: $(PROFILE) ($(board), $(mass) mg)"
	@mkdir -p $(app)/src $(app)/TinyMPC-ADMM/src/tinympc
	@for f in Kbuild src/Kbuild src/*.cpp TinyMPC-ADMM/src/tinympc/Kbuild TinyMPC-ADMM/src/tinympc/*.cpp; do \
		ln -sfn "$(CURDIR)/$$f" "$(app)/$$f" || exit 1; \
	done

$(out)/.config: $(defconfig) app-config $(header) Makefile | prepare
	@cat $(defconfig) app-config > $(out)/profile.config
	@echo 'CONFIG_ENABLE_THRUST_BAT_COMPENSATED=$(compensation)' >> $(out)/profile.config
ifeq ($(board),cf2)
	@echo 'CONFIG_CRAZYFLIE_LEGACY_PROPELLERS=y' >> $(out)/profile.config
endif
	@printf '\nCONFIG_MODIFY_CF_MASS=y\nCONFIG_MODIFIED_CF_MASS=%s\n' "$(mass)" >> $(out)/profile.config
	@$(MAKE) $(fwargs) KCONFIG_ALLCONFIG=$(out)/profile.config alldefconfig

check-config: $(out)/.config | prepare
	@for entry in CONFIG_PLATFORM_$(platform)=y CONFIG_CONTROLLER_OOT=y \
		"$(compensation_check)" CONFIG_MODIFIED_CF_MASS=$(mass) $(board_checks); do \
		grep -Fxq "$$entry" "$<" || { echo "Expected $$entry in $<. Run make clean PROFILE=$(PROFILE) and rebuild." >&2; exit 1; }; \
	done

menuconfig nconfig xconfig gconfig: check-config
	@$(MAKE) $(fwargs) $@

cload: all
	@$(MAKE) $(fwargs) cload

test:
	PROFILE=$(PROFILE) python3 tests/test_local_frame.py
	PROFILE=$(PROFILE) python3 tests/test_firmware.py

clean:
	$(RM) -r "build/$(variant)"
