include Makefile
health-test:
	$(CC) -std=c11 -O2 $(COMMON_DEFS) $(INC) -DAMS_BUILD_PROFILE=4 -ffunction-sections -fdata-sections ../../health-test.c ../Core/Src/measurement/ams_measurement.c -Wl,--gc-sections -o ../../health-test.exe -lm
