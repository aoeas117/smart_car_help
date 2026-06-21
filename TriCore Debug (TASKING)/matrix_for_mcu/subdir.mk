################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
CPP_SRCS += \
"../matrix_for_mcu/matrix_test.cpp" 

COMPILED_SRCS += \
"matrix_for_mcu/matrix_test.src" 

CPP_DEPS += \
"./matrix_for_mcu/matrix_test.d" 

OBJS += \
"matrix_for_mcu/matrix_test.o" 


# Each subdirectory must supply rules for building sources it contributes
"matrix_for_mcu/matrix_test.src":"../matrix_for_mcu/matrix_test.cpp" "matrix_for_mcu/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fD:/Projects/Aurix_Projects/matrix_test/TriCore Debug (TASKING)/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"matrix_for_mcu/matrix_test.o":"matrix_for_mcu/matrix_test.src" "matrix_for_mcu/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"

clean: clean-matrix_for_mcu

clean-matrix_for_mcu:
	-$(RM) ./matrix_for_mcu/matrix_test.d ./matrix_for_mcu/matrix_test.o ./matrix_for_mcu/matrix_test.src

.PHONY: clean-matrix_for_mcu

