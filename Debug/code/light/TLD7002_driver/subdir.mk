################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
"../code/light/TLD7002_driver/TLD7002FuncLayer.c" \
"../code/light/TLD7002_driver/TLD7002_ControlLayer.c" \
"../code/light/TLD7002_driver/TLD7002_ServiceLayer.c" 

COMPILED_SRCS += \
"code/light/TLD7002_driver/TLD7002FuncLayer.src" \
"code/light/TLD7002_driver/TLD7002_ControlLayer.src" \
"code/light/TLD7002_driver/TLD7002_ServiceLayer.src" 

C_DEPS += \
"./code/light/TLD7002_driver/TLD7002FuncLayer.d" \
"./code/light/TLD7002_driver/TLD7002_ControlLayer.d" \
"./code/light/TLD7002_driver/TLD7002_ServiceLayer.d" 

OBJS += \
"code/light/TLD7002_driver/TLD7002FuncLayer.o" \
"code/light/TLD7002_driver/TLD7002_ControlLayer.o" \
"code/light/TLD7002_driver/TLD7002_ServiceLayer.o" 


# Each subdirectory must supply rules for building sources it contributes
"code/light/TLD7002_driver/TLD7002FuncLayer.src":"../code/light/TLD7002_driver/TLD7002FuncLayer.c" "code/light/TLD7002_driver/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/light/TLD7002_driver/TLD7002FuncLayer.o":"code/light/TLD7002_driver/TLD7002FuncLayer.src" "code/light/TLD7002_driver/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/light/TLD7002_driver/TLD7002_ControlLayer.src":"../code/light/TLD7002_driver/TLD7002_ControlLayer.c" "code/light/TLD7002_driver/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/light/TLD7002_driver/TLD7002_ControlLayer.o":"code/light/TLD7002_driver/TLD7002_ControlLayer.src" "code/light/TLD7002_driver/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/light/TLD7002_driver/TLD7002_ServiceLayer.src":"../code/light/TLD7002_driver/TLD7002_ServiceLayer.c" "code/light/TLD7002_driver/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/light/TLD7002_driver/TLD7002_ServiceLayer.o":"code/light/TLD7002_driver/TLD7002_ServiceLayer.src" "code/light/TLD7002_driver/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"

clean: clean-code-2f-light-2f-TLD7002_driver

clean-code-2f-light-2f-TLD7002_driver:
	-$(RM) ./code/light/TLD7002_driver/TLD7002FuncLayer.d ./code/light/TLD7002_driver/TLD7002FuncLayer.o ./code/light/TLD7002_driver/TLD7002FuncLayer.src ./code/light/TLD7002_driver/TLD7002_ControlLayer.d ./code/light/TLD7002_driver/TLD7002_ControlLayer.o ./code/light/TLD7002_driver/TLD7002_ControlLayer.src ./code/light/TLD7002_driver/TLD7002_ServiceLayer.d ./code/light/TLD7002_driver/TLD7002_ServiceLayer.o ./code/light/TLD7002_driver/TLD7002_ServiceLayer.src

.PHONY: clean-code-2f-light-2f-TLD7002_driver

