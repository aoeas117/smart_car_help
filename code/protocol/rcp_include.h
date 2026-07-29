#ifndef RCP_INCLUDE_H
#define RCP_INCLUDE_H

#ifdef __cplusplus
extern "C" {
#endif
	


#include "cJSON.h"
#include "MemPool.h"


//data struct
#include "rcp_type.h"

#include "rcp_error.h"

#include "ano_receive.h"
#include "ano_send.h"
//user
#include "rcp_user.h"

//source
#include "rcp_Category.h"
#include "rcp_Tag.h"
#include "rcp_message.h"


//stdlib
#include <stdlib.h>
#include <string.h>
#include <stdio.h>



#ifdef __cplusplus
}
#endif


#endif
