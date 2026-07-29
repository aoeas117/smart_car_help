################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
"../code/light/zf_device_dot_matrix_screen.c" \
"../code/light/zf_device_tld7002.c" 

COMPILED_SRCS += \
"code/light/zf_device_dot_matrix_screen.src" \
"code/light/zf_device_tld7002.src" 

C_DEPS += \
"./code/light/zf_device_dot_matrix_screen.d" \
"./code/light/zf_device_tld7002.d" 

OBJS += \
"code/light/zf_device_dot_matrix_screen.o" \
"code/light/zf_device_tld7002.o" 


# Each subdirectory must supply rules for building sources it contributes
"code/light/zf_device_dot_matrix_screen.src":"../code/light/zf_device_dot_matrix_screen.c" "code/light/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/light/zf_device_dot_matrix_screen.o":"code/light/zf_device_dot_matrix_screen.src" "code/light/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/light/zf_device_tld7002.src":"../code/light/zf_device_tld7002.c" "code/light/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/light/zf_device_tld7002.o":"code/light/zf_device_tld7002.src" "code/light/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"

clean: clean-code-2f-light

clean-code-2f-light:
	-$(RM) ./code/light/zf_device_dot_matrix_screen.d ./code/light/zf_device_dot_matrix_screen.o ./code/light/zf_device_dot_matrix_screen.src ./code/light/zf_device_tld7002.d ./code/light/zf_device_tld7002.o ./code/light/zf_device_tld7002.src

.PHONY: clean-code-2f-light

