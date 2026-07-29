################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
"../code/protocol/MemPool.c" \
"../code/protocol/ano_receive.c" \
"../code/protocol/ano_send.c" \
"../code/protocol/cJSON.c" \
"../code/protocol/cJSON_Utils.c" \
"../code/protocol/protocol_dispatcher.c" \
"../code/protocol/rcp_Category.c" \
"../code/protocol/rcp_Tag.c" \
"../code/protocol/rcp_message.c" \
"../code/protocol/rcp_user.c" 

COMPILED_SRCS += \
"code/protocol/MemPool.src" \
"code/protocol/ano_receive.src" \
"code/protocol/ano_send.src" \
"code/protocol/cJSON.src" \
"code/protocol/cJSON_Utils.src" \
"code/protocol/protocol_dispatcher.src" \
"code/protocol/rcp_Category.src" \
"code/protocol/rcp_Tag.src" \
"code/protocol/rcp_message.src" \
"code/protocol/rcp_user.src" 

C_DEPS += \
"./code/protocol/MemPool.d" \
"./code/protocol/ano_receive.d" \
"./code/protocol/ano_send.d" \
"./code/protocol/cJSON.d" \
"./code/protocol/cJSON_Utils.d" \
"./code/protocol/protocol_dispatcher.d" \
"./code/protocol/rcp_Category.d" \
"./code/protocol/rcp_Tag.d" \
"./code/protocol/rcp_message.d" \
"./code/protocol/rcp_user.d" 

OBJS += \
"code/protocol/MemPool.o" \
"code/protocol/ano_receive.o" \
"code/protocol/ano_send.o" \
"code/protocol/cJSON.o" \
"code/protocol/cJSON_Utils.o" \
"code/protocol/protocol_dispatcher.o" \
"code/protocol/rcp_Category.o" \
"code/protocol/rcp_Tag.o" \
"code/protocol/rcp_message.o" \
"code/protocol/rcp_user.o" 


# Each subdirectory must supply rules for building sources it contributes
"code/protocol/MemPool.src":"../code/protocol/MemPool.c" "code/protocol/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/protocol/MemPool.o":"code/protocol/MemPool.src" "code/protocol/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/protocol/ano_receive.src":"../code/protocol/ano_receive.c" "code/protocol/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/protocol/ano_receive.o":"code/protocol/ano_receive.src" "code/protocol/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/protocol/ano_send.src":"../code/protocol/ano_send.c" "code/protocol/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/protocol/ano_send.o":"code/protocol/ano_send.src" "code/protocol/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/protocol/cJSON.src":"../code/protocol/cJSON.c" "code/protocol/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/protocol/cJSON.o":"code/protocol/cJSON.src" "code/protocol/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/protocol/cJSON_Utils.src":"../code/protocol/cJSON_Utils.c" "code/protocol/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/protocol/cJSON_Utils.o":"code/protocol/cJSON_Utils.src" "code/protocol/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/protocol/protocol_dispatcher.src":"../code/protocol/protocol_dispatcher.c" "code/protocol/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/protocol/protocol_dispatcher.o":"code/protocol/protocol_dispatcher.src" "code/protocol/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/protocol/rcp_Category.src":"../code/protocol/rcp_Category.c" "code/protocol/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/protocol/rcp_Category.o":"code/protocol/rcp_Category.src" "code/protocol/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/protocol/rcp_Tag.src":"../code/protocol/rcp_Tag.c" "code/protocol/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/protocol/rcp_Tag.o":"code/protocol/rcp_Tag.src" "code/protocol/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/protocol/rcp_message.src":"../code/protocol/rcp_message.c" "code/protocol/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/protocol/rcp_message.o":"code/protocol/rcp_message.src" "code/protocol/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
"code/protocol/rcp_user.src":"../code/protocol/rcp_user.c" "code/protocol/subdir.mk"
	cctc -cs --dep-file="$*.d" --misrac-version=2012 -D__CPU__=tc26xb "-fC:/Users/ASUS/Desktop/smart_car_help/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
"code/protocol/rcp_user.o":"code/protocol/rcp_user.src" "code/protocol/subdir.mk"
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"

clean: clean-code-2f-protocol

clean-code-2f-protocol:
	-$(RM) ./code/protocol/MemPool.d ./code/protocol/MemPool.o ./code/protocol/MemPool.src ./code/protocol/ano_receive.d ./code/protocol/ano_receive.o ./code/protocol/ano_receive.src ./code/protocol/ano_send.d ./code/protocol/ano_send.o ./code/protocol/ano_send.src ./code/protocol/cJSON.d ./code/protocol/cJSON.o ./code/protocol/cJSON.src ./code/protocol/cJSON_Utils.d ./code/protocol/cJSON_Utils.o ./code/protocol/cJSON_Utils.src ./code/protocol/protocol_dispatcher.d ./code/protocol/protocol_dispatcher.o ./code/protocol/protocol_dispatcher.src ./code/protocol/rcp_Category.d ./code/protocol/rcp_Category.o ./code/protocol/rcp_Category.src ./code/protocol/rcp_Tag.d ./code/protocol/rcp_Tag.o ./code/protocol/rcp_Tag.src ./code/protocol/rcp_message.d ./code/protocol/rcp_message.o ./code/protocol/rcp_message.src ./code/protocol/rcp_user.d ./code/protocol/rcp_user.o ./code/protocol/rcp_user.src

.PHONY: clean-code-2f-protocol

