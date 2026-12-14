#===================== Integration tests configuration ========================#
# Integration tests of Can module on target (STM32C0, compile and link only). Registered in module
# CMakeLists.txt by IntegrationTesting_AddPath() and created by
# IntegrationTesting_Generate() in "IntegrationTest" build
# (see EmBi_Platform/CMake/IntegrationTesting/README.md).
#
# No external wiring: the controller runs in the internal loop-back mode, no transceiver is needed.
# FDCAN1 exists on the STM32C092 line only, on the other lines the same set reports the
# "not available" behaviour of the module.
#
# The test set is independent - target interface (entry point, initialization,
# fault handlers, system reset) is implemented by ItTarget_Can.c and
# all libraries of the firmware are listed here.

# StartUp calls BspMain() - the entry point of the test firmware is provided by
# the test set (BspMain.h, ItTarget_Can.c)
if(NOT TARGET BspMain_Lib)
    add_library(BspMain_Lib INTERFACE)
    target_include_directories(BspMain_Lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})
endif()

IntegrationTesting_Add_Test(
    NAME            Can
    TEST_SOURCE     ItTest_Can.c
    SOURCES         ItTarget_Can.c      # Target interface of the test set
    LINK_LIBS       StartUp_Lib         # Startup code (calls BspMain)
                    Nvic_Lib            # Fault handlers, system reset (ItTarget)
                    Can_Lib
                    Gpio_Lib            # Pin configuration
                    Rcc_Lib             # Kernel clock
    TIMEOUT         60
)
