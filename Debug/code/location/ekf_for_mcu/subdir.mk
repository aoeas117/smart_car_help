################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
CPP_SRCS += \
"../code/location/ekf_for_mcu/ins_c_api.cpp" 

COMPILED_SRCS += \
"code/location/ekf_for_mcu/ins_c_api.src" 

CPP_DEPS += \
"./code/location/ekf_for_mcu/ins_c_api.d" 

OBJS += \
"code/location/ekf_for_mcu/ins_c_api.o" 


# Each subdirectory must supply rules for building sources it contributes
"code/location/ekf_for_mcu/ins_c_api.src":"../code/location/ekf_for_mcu/ins_c_api.cpp" "code/location/ekf_for_mcu/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/location/ekf_for_mcu/ins_c_api.o":"code/location/ekf_for_mcu/ins_c_api.src" "code/location/ekf_for_mcu/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"

clean: clean-code-2f-location-2f-ekf_for_mcu

clean-code-2f-location-2f-ekf_for_mcu:
	-$(RM) ./code/location/ekf_for_mcu/ins_c_api.d ./code/location/ekf_for_mcu/ins_c_api.o ./code/location/ekf_for_mcu/ins_c_api.src

.PHONY: clean-code-2f-location-2f-ekf_for_mcu

