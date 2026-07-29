################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
"../code/control/control_attitude.c" \
"../code/control/control_bicycle.c" \
"../code/control/control_chassis.c" \
"../code/control/control_encoder.c" \
"../code/control/control_filiter.c" \
"../code/control/control_fuzzy.c" \
"../code/control/control_heading.c" \
"../code/control/control_motor.c" \
"../code/control/control_path.c" \
"../code/control/control_pid.c" \
"../code/control/control_remote.c" \
"../code/control/control_speed.c" \
"../code/control/control_steer.c" \
"../code/control/control_user.c" 

COMPILED_SRCS += \
"code/control/control_attitude.src" \
"code/control/control_bicycle.src" \
"code/control/control_chassis.src" \
"code/control/control_encoder.src" \
"code/control/control_filiter.src" \
"code/control/control_fuzzy.src" \
"code/control/control_heading.src" \
"code/control/control_motor.src" \
"code/control/control_path.src" \
"code/control/control_pid.src" \
"code/control/control_remote.src" \
"code/control/control_speed.src" \
"code/control/control_steer.src" \
"code/control/control_user.src" 

C_DEPS += \
"./code/control/control_attitude.d" \
"./code/control/control_bicycle.d" \
"./code/control/control_chassis.d" \
"./code/control/control_encoder.d" \
"./code/control/control_filiter.d" \
"./code/control/control_fuzzy.d" \
"./code/control/control_heading.d" \
"./code/control/control_motor.d" \
"./code/control/control_path.d" \
"./code/control/control_pid.d" \
"./code/control/control_remote.d" \
"./code/control/control_speed.d" \
"./code/control/control_steer.d" \
"./code/control/control_user.d" 

OBJS += \
"code/control/control_attitude.o" \
"code/control/control_bicycle.o" \
"code/control/control_chassis.o" \
"code/control/control_encoder.o" \
"code/control/control_filiter.o" \
"code/control/control_fuzzy.o" \
"code/control/control_heading.o" \
"code/control/control_motor.o" \
"code/control/control_path.o" \
"code/control/control_pid.o" \
"code/control/control_remote.o" \
"code/control/control_speed.o" \
"code/control/control_steer.o" \
"code/control/control_user.o" 


# Each subdirectory must supply rules for building sources it contributes
"code/control/control_attitude.src":"../code/control/control_attitude.c" "code/control/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/control/control_attitude.o":"code/control/control_attitude.src" "code/control/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/control/control_bicycle.src":"../code/control/control_bicycle.c" "code/control/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/control/control_bicycle.o":"code/control/control_bicycle.src" "code/control/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/control/control_chassis.src":"../code/control/control_chassis.c" "code/control/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/control/control_chassis.o":"code/control/control_chassis.src" "code/control/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/control/control_encoder.src":"../code/control/control_encoder.c" "code/control/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/control/control_encoder.o":"code/control/control_encoder.src" "code/control/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/control/control_filiter.src":"../code/control/control_filiter.c" "code/control/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/control/control_filiter.o":"code/control/control_filiter.src" "code/control/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/control/control_fuzzy.src":"../code/control/control_fuzzy.c" "code/control/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/control/control_fuzzy.o":"code/control/control_fuzzy.src" "code/control/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/control/control_heading.src":"../code/control/control_heading.c" "code/control/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/control/control_heading.o":"code/control/control_heading.src" "code/control/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/control/control_motor.src":"../code/control/control_motor.c" "code/control/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/control/control_motor.o":"code/control/control_motor.src" "code/control/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/control/control_path.src":"../code/control/control_path.c" "code/control/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/control/control_path.o":"code/control/control_path.src" "code/control/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/control/control_pid.src":"../code/control/control_pid.c" "code/control/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/control/control_pid.o":"code/control/control_pid.src" "code/control/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/control/control_remote.src":"../code/control/control_remote.c" "code/control/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/control/control_remote.o":"code/control/control_remote.src" "code/control/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/control/control_speed.src":"../code/control/control_speed.c" "code/control/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/control/control_speed.o":"code/control/control_speed.src" "code/control/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/control/control_steer.src":"../code/control/control_steer.c" "code/control/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/control/control_steer.o":"code/control/control_steer.src" "code/control/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/control/control_user.src":"../code/control/control_user.c" "code/control/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/control/control_user.o":"code/control/control_user.src" "code/control/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"

clean: clean-code-2f-control

clean-code-2f-control:
	-$(RM) ./code/control/control_attitude.d ./code/control/control_attitude.o ./code/control/control_attitude.src ./code/control/control_bicycle.d ./code/control/control_bicycle.o ./code/control/control_bicycle.src ./code/control/control_chassis.d ./code/control/control_chassis.o ./code/control/control_chassis.src ./code/control/control_encoder.d ./code/control/control_encoder.o ./code/control/control_encoder.src ./code/control/control_filiter.d ./code/control/control_filiter.o ./code/control/control_filiter.src ./code/control/control_fuzzy.d ./code/control/control_fuzzy.o ./code/control/control_fuzzy.src ./code/control/control_heading.d ./code/control/control_heading.o ./code/control/control_heading.src ./code/control/control_motor.d ./code/control/control_motor.o ./code/control/control_motor.src ./code/control/control_path.d ./code/control/control_path.o ./code/control/control_path.src ./code/control/control_pid.d ./code/control/control_pid.o ./code/control/control_pid.src ./code/control/control_remote.d ./code/control/control_remote.o ./code/control/control_remote.src ./code/control/control_speed.d ./code/control/control_speed.o ./code/control/control_speed.src ./code/control/control_steer.d ./code/control/control_steer.o ./code/control/control_steer.src ./code/control/control_user.d ./code/control/control_user.o ./code/control/control_user.src

.PHONY: clean-code-2f-control

