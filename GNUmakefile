# Keep the CubeMX-generated Makefile intact; extend the existing GNU Make build.
include Makefile

C_SOURCES += modules/vtx/vtx_control.c modules/heat_control/heat_control.c
C_INCLUDES += -Imodules/vtx -Imodules/heat_control
vpath %.c modules/vtx modules/heat_control

$(BUILD_DIR)/$(TARGET).elf: $(BUILD_DIR)/vtx_control.o $(BUILD_DIR)/heat_control.o GNUmakefile
$(OBJECTS): GNUmakefile
