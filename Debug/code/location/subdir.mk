################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
"../code/location/icm42688.c" \
"../code/location/ins_middleware.c" \
"../code/location/nav_location.c" \
"../code/location/t0009_gps.c" 

COMPILED_SRCS += \
"code/location/icm42688.src" \
"code/location/ins_middleware.src" \
"code/location/nav_location.src" \
"code/location/t0009_gps.src" 

C_DEPS += \
"./code/location/icm42688.d" \
"./code/location/ins_middleware.d" \
"./code/location/nav_location.d" \
"./code/location/t0009_gps.d" 

OBJS += \
"code/location/icm42688.o" \
"code/location/ins_middleware.o" \
"code/location/nav_location.o" \
"code/location/t0009_gps.o" 


# Each subdirectory must supply rules for building sources it contributes
"code/location/icm42688.src":"../code/location/icm42688.c" "code/location/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/location/icm42688.o":"code/location/icm42688.src" "code/location/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/location/ins_middleware.src":"../code/location/ins_middleware.c" "code/location/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/location/ins_middleware.o":"code/location/ins_middleware.src" "code/location/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/location/nav_location.src":"../code/location/nav_location.c" "code/location/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/location/nav_location.o":"code/location/nav_location.src" "code/location/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/location/t0009_gps.src":"../code/location/t0009_gps.c" "code/location/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/location/t0009_gps.o":"code/location/t0009_gps.src" "code/location/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"

clean: clean-code-2f-location

clean-code-2f-location:
	-$(RM) ./code/location/icm42688.d ./code/location/icm42688.o ./code/location/icm42688.src ./code/location/ins_middleware.d ./code/location/ins_middleware.o ./code/location/ins_middleware.src ./code/location/nav_location.d ./code/location/nav_location.o ./code/location/nav_location.src ./code/location/t0009_gps.d ./code/location/t0009_gps.o ./code/location/t0009_gps.src

.PHONY: clean-code-2f-location

