/**
 * @file        STDYWHL.c
 * @brief       Driver Module for Driver STDYWHL.
 * @note        TemplateDetailsDescription.\n
 *
 * @author      sde
 * @date        23/01/2025
 * @version     1.0
 */
// ********************************************************************
// *                      Includes
// ********************************************************************
#include "./STDYWHL.h"
#include "./STDYWHL_ConfigPrivate.h"

#include "Library/SafeMem/SafeMem.h"
#include "Library/QUEUE/Src/LIBQueue.h"
#include "APP_CTRL/APP_SYS/Src/APP_SYS.h"
#include "FMK_HAL/FMK_CAN/Src/FMK_FDCAN.h"
// ********************************************************************
// *                      Defines
// ********************************************************************
#if defined(__arm__) || defined(__thumb__)
    #define STDYWHL_IRQ_DISABLE() __disable_irq()
    #define STDYWHL_IRQ_ENABLE()  __enable_irq()
#else
    #define STDYWHL_IRQ_DISABLE() ((void)0)
    #define STDYWHL_IRQ_ENABLE()  ((void)0)
#endif

#define STDYWHL_CFGTYPE_INTEGER ((t_uint8)0x00U)
#define STDYWHL_CFGTYPE_FLOAT   ((t_uint8)0x01U)

#define STDYWHL_CALIBTYPE_PHASE ((t_uint8)0X00)
#define STDYWHL_CALIBTYPE_ECDR  ((t_uint8)0X00)

// ********************************************************************
// *                      Types
// ********************************************************************
///@brief motor fsm state 
typedef enum 
{
    STDYWHL_FSM_STS_IDLE = 0,
    STDYWHL_FSM_STS_READ_CFG,
    STDYWHL_FSM_STS_APPLY_CFG,
    STDYWHL_FSM_STS_READY,
    STDYWHL_FSM_STS_OPE
} t_eSTDYWHL_FsmState;

/// @brief motor fsm operational state
typedef enum
{
    STDYWHL_FSM_OPE_PRE_RUN = 0,
    STDYWHL_FSM_OPE_WAIT_START_ACK,
    STDYWHL_FSM_OPE_RUNNING,
    STDYWHL_FSM_OPE_CALIBRATION,
    STDYWHL_FSM_OPE_POST_RUN,
    STDYWHL_FSM_OPE_WAIT_STOP_ACK
} t_eSTDYWHL_FsmRunState;

///@brief motor fsm calibration state
typedef enum 
{
    STDYWHL_FSM_CALIB_SEND_PHASE_ORDER = 0,
    STDYWHL_FSM_CALIB_WAIT_PHASE_ORDER,
    STDYWHL_FSM_CALIB_SEND_ENCODER,
    STDYWHL_FSM_CALIB_WAIT_ENCODER,
} t_eSTDYWHL_FsmCalibState;

/// @brief parameter status 
typedef enum 
{
    STDYWHL_SOPRM_STATE_IDLE = 0,
    STDYWHL_SOPRM_STATE_WAIT_GET_ACK,
    STDYWHL_SOPRM_STATE_APPLIED,
    STDYWHL_SOPRM_STATE_WAIT_APPLY_ACK,
    STDYWHL_SOPRM_STATE_WAIT_REFRESH_ACK,
    STDYWHL_SOPRM_STATE_WAIT_RESET_ACK,
    STDYWHL_SOPRM_STATE_ERROR,
} t_eSTDYWHL_CfgPrmState;

///@brief Acknowledge state 
typedef enum
{
    STDYWHL_ACK_STS_IDLE = 0,
    STDYWHL_ACK_STS_DRV_ERROR,
    STDYWHL_ACK_STS_REQ_ACK,
    STDYWHL_ACK_STS_RCV_ACK_OK,
    STDYWHL_ACK_STS_RCV_ACK_ERROR,
} t_eSTDYWHL_AckSts;

///@brief Control Type sts
typedef enum 
{
    STDYWHL_CTRL_STS_OFF = 0,
    STDYWHL_CTRL_STS_ON,
    STDYWHL_CTRL_STS_REQ_OFF,
} t_eSTDYWHL_CtrlSts;
/* CAUTION : Automatic generated code section for Enum: Start */

/* CAUTION : Automatic generated code section for Enum: End */
//-----------------------------ENUM TYPES-----------------------------//
typedef struct 
{
    t_uint32 msgId_u32;                             //---- Id of the message ----//
    t_uint8 data_ua8[STDYWHL_CAN_PAYLOAD_LEN];       //---- Payload data ----//
} t_sSTDYWHL_msgPayload;
//-----------------------------UNION TYPES-----------------------------//


/// @brief Set point information
typedef struct
{
    t_eSTDYWHL_CtrlType ctrlType_e;
    t_eSTDYWHL_CtrlSts ctrlSts_e;
    t_uSTDYWHL_MotorCmd value_u;
    t_uint32 duration_u32;
    t_bool isReq_b;
} t_sSTDYWHL_SetPointInfo;

/// @brief Control feedback information
typedef struct 
{
    t_float32 position_rad;
    t_float32 velocity_rads;
    t_float32 torque_nm;
    t_float32 temperature_f32;
} t_sSTDYWHL_FeedbackInfo;

///@brief structure answier information 
typedef struct 
{
    t_eSTDYWHL_FaultId faultID_e;
    t_eSTDYWHL_RetCode mtrRet_e;
} t_sSTDYWHL_AnswerInfo;

typedef struct
{
    t_float32 currValue_f32;
    t_eSTDYWHL_CfgPrmState state_e;
} t_sSTDYWHL_CfgPrmInfo;

typedef struct 
{
    t_uint32 timeWait_u32;
    t_bool isRcv_b;
} t_sSTDYWHL_CmdTimeStamp;
///@brief motor command variable
typedef struct
{
    t_eSTDYWHL_MotorId selfId_e;
    t_eSTDYWHL_FsmState fsmSts_e;
    t_eSTDYWHL_FsmRunState fsmOpeSts_e;
    t_eSTDYWHL_FsmCalibState fsmCalibSts_e;
    t_sSTDYWHL_AnswerInfo aswInfo;
    t_sSTDYWHL_SetPointInfo setPointInfo_s;
    t_sSTDYWHL_FeedbackInfo feedbackInfo_s;
    t_eSTDYWHL_MtrSts reqState_e;
    t_eSTDYWHL_AckSts ackSts_e;
    t_sSTDYWHL_MotorCfg * cfg_ps;
    t_sSTDYWHL_CfgPrmInfo * cfgPrmIntInfo_pas;
    t_sSTDYWHL_CfgPrmInfo * cfgPrmFloatInfo_pas;
    t_sSTDYWHL_CmdTimeStamp * CmdRcvInfo_pas;
    t_cbSTDYWHL_ErrorCallback * errorCb_pcb;
    t_bool isConfigured_b;
} t_sSTDYWHL_MotorInfo;
//-----------------------------STRUCT TYPES---------------------------//

/* CAUTION : Automatic generated code section : Start */

/* CAUTION : Automatic generated code section : End */

//-----------------------------TYPEDEF TYPES---------------------------//

// ********************************************************************
// *                      Variables
// ********************************************************************
///@brief module state
static t_eCyclicModState g_STDYWHL_ModState_e;

///@brief motor current parameter
static t_sSTDYWHL_CfgPrmInfo g_MotorCfgPrmIntInfo_as[STDYWHL_MOTOR_ID_NB][STDYWHL_CFGPRM_INT_NB];
static t_sSTDYWHL_CfgPrmInfo g_MotorCfgPrmFloatInfo_as[STDYWHL_MOTOR_ID_NB][STDYWHL_CFGPRM_FLOAT_NB];
static t_sSTDYWHL_CmdTimeStamp g_IsCmdMotrRcv_as[STDYWHL_MOTOR_ID_NB][STDYWHL_CMD_NB];
static t_sSTDYWHL_MotorCfg g_mtrCfg_as[STDYWHL_MOTOR_ID_NB];

///@brief motor information
static t_sSTDYWHL_MotorInfo g_MotorInfo_as[STDYWHL_MOTOR_ID_NB];

///@brief Queue Managment 
t_sLIBQUEUE_QueueCore g_RxSoftQueueMngmt_s;
t_sSTDYWHL_msgPayload g_msgPayloadBuffer_as[STDYWHL_RX_BUFFER_SIZE];

///@brief managment of absence driver 
t_uint32 g_lastCmdRcvTime_u32 = 0U;
//********************************************************************************
//                      Local functions - Prototypes
//********************************************************************************
/**
 * @brief Handle the global pre-operational module state.
 * @details Keep module alive while waiting to switch to operational state.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_PreOpeState(void);
/**
 * @brief Handle the global operational module state.
 * @details Process RX queue messages then run each motor state machine.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_OperationalState(void);
/**
 * @brief Handle the global configuration module state.
 * @details Configure CAN RX registration and transition module to operation.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_ConfigurationState(void);
/**
 * @brief Handle the global error module state.
 * @details Keep default behavior while waiting for upper-level recovery.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_ErrorState(void);
/**
 * @brief Run one motor high-level FSM cycle.
 * @details Perform diagnostics, then dispatch to current motor FSM state.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDHYWHL_MtrStateMachine(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps);
/**
 * @brief Handle motor FSM idle state.
 * @details Validate requested state and wait until motor is requested ON.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_FsmMtr_Idle(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps);
/**
 * @brief Handle motor FSM configuration read state.
 * @details Retrieve motor integer/float configuration parameters over CAN.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_FsmMtr_ReadCfg(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps);
/**
 * @brief Handle motor FSM configuration apply state.
 * @details Compare local target config and send modified integer parameters.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_FsmMtr_ApplyCfg(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps);
/**
 * @brief Handle motor FSM ready state.
 * @details Check motor status/retcode and allow transition to operational FSM.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_FsmMtr_Ready(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps);
/**
 * @brief Handle motor operational sub-FSM dispatcher.
 * @details Run PRE_RUN/WAIT_START/RUNNING/CALIB/POST_RUN/WAIT_STOP substates.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_FsmMtr_Operational(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps);
/**
 * @brief Handle operational PRE_RUN substate.
 * @details Send start-motor command when requested state is ON.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_FsmMtr_Ope_PreRun(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps);
/**
 * @brief Handle operational WAIT_START_ACK substate.
 * @details Wait start command response and detect timeout/absence fault.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_FsmMtr_Ope_WaitStartAck(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps);
/**
 * @brief Handle operational RUNNING substate.
 * @details Clamp requested setpoint, send control command and monitor feedback limits.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_FsmMtr_Ope_Running(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps);
/**
 * @brief Handle operational CALIBRATION substate.
 * @details Run phase-order then encoder calibration sequence and wait ACK.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_FsmMtr_Ope_Calibration(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps);
/**
 * @brief Handle operational WAIT_STOP_ACK substate.
 * @details Wait stop command acknowledgment and detect timeout/absence fault.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_FsmMtr_Ope_WaitStopAck(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps);
/**
 * @brief Handle operational POST_RUN substate.
 * @details Send stop command before moving to WAIT_STOP_ACK state.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_FsmMtr_Ope_PostRun(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps);
/**
 * @brief Build and send one motor CAN command frame.
 * @details Fill command payload from command type and update TX timestamp/ack context.
 * ----------------------------------------------------------------------------
 * @param[in] f_MtrID_e : motor ID.
 * @param[in] f_CmdID_e : command ID to send.
 * @param[in] f_cmdValue_pu : command payload union (can be NULL for payload-less commands).
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_SendCmd( t_eSTDYWHL_MotorId f_MtrID_e,
                                        t_eSTDYWHL_FrameCmd f_CmdID_e, 
                                        t_uSTDYWHL_CmdValue * f_cmdValue_pu);
/**
 * @brief Interpret one received motor CAN payload.
 * @details Decode frame command ID, update local states/feedback and timestamps.
 * ----------------------------------------------------------------------------
 * @param[in] f_msgPayload_s : received message ID and payload bytes.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_RequestInterpreter(t_sSTDYWHL_msgPayload f_msgPayload_s);
/**
 * @brief Find local parameter index from protocol parameter type and ID.
 * @details Map integer/float/runtime protocol IDs to local enum indexes.
 * ----------------------------------------------------------------------------
 * @param[in] f_prmType_e : parameter type domain.
 * @param[in] f_cfgId_u8 : protocol parameter ID.
 * @param[out] f_SoprmID_pu8 : mapped local parameter index.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_FindPrmIndex(t_eSTDYWHL_PrmType f_prmType_e,
                                            t_uint8 f_cfgId_u8,
                                            t_uint8 *f_SoprmID_pu8);
/**
 * @brief Find runtime parameter index from runtime type and ID.
 * @details Resolve runtime protocol ID into runtime parameter array index.
 * ----------------------------------------------------------------------------
 * @param[in] f_cfgType_u8 : protocol runtime type.
 * @param[in] f_cfgId_u8 : protocol runtime ID.
 * @param[out] f_prmIdx_pu8 : mapped runtime index.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_FindRuntimePrmIndex(t_uint8 f_cfgType_u8, t_uint8 f_cfgId_u8, t_uint8 *f_prmIdx_pu8);
/**
 * @brief Update local parameter state/value from one response frame.
 * @details Decode response according to frame type and update cfg/runtime status.
 * ----------------------------------------------------------------------------
 * @param[in] f_frameID_e : command frame type that triggered the response.
 * @param[in] f_mtrInfo_ps : motor context to update.
 * @param[in] f_msgPayload_s : response payload.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_UpdatePrm(   t_eSTDYWHL_FrameCmd f_frameID_e,
                                            t_sSTDYWHL_MotorInfo *f_mtrInfo_ps,
                                            t_sSTDYWHL_msgPayload f_msgPayload_s);
/**
 * @brief Send one integer configuration parameter modification command.
 * @details Build and send CFG_MODIFY frame then move parameter state to WAIT_APPLY_ACK.
 * ----------------------------------------------------------------------------
 * @param[in] f_MtrID_e : motor ID.
 * @param[in] f_prmID_e : local integer config parameter ID.
 * @param[in] f_prmValue_u32 : value to send.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static t_eReturnCode s_STDYWHL_SendCfgPrm(  t_eSTDYWHL_MotorId f_MtrID_e,
                                            t_eSTDYWHL_CfgPrmIntId f_prmID_e,
                                            t_uint32 f_prmValue_u32);
/**
 * @brief Update receive timestamp and ACK flag for one command.
 * @details Match incoming command marker and set corresponding command as received.
 * ----------------------------------------------------------------------------
 * @param[in] f_msgID_u32 : received message identifier/marker.
 * @param[in] f_mtrInfo_ps : motor context to update.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */                                       
static t_eReturnCode s_STDYWHL_UpdateTimeStampsRcv( t_uint32 f_msgID_u32, 
                                                    t_sSTDYWHL_MotorInfo * f_mtrInfo_ps);
/**
 * @brief CAN RX callback entry for this driver.
 * @details Validate RX event then push payload into software queue.
 * ----------------------------------------------------------------------------
 * @param[in] f_Node_e : CAN node ID.
 * @param[in] f_RxItem_s : received item and payload.
 * @param[in] f_NodeStatus_e : node health status.
 * ----------------------------------------------------------------------------
 * @return RC_OK : The state finish, pass to new state from fsm
 * @return RC_WARNNING_PENDING : The State is on going 
 * @return ohters : @ref t_eReturnCode
 */
static void s_STDYWHL_CanRcvCallback(t_eFMKFDCAN_NodeList f_Node_e,
                                    t_sFMKFDCAN_RxItemEvent f_RxItem_s, 
                                    t_eFMKFDCAN_NodeStatus f_NodeStatus_e);

//********************************************************************************
//                      Public functions - Implementation
//********************************************************************************
/*********************************
 * STDYWHL_Init
 *********************************/
t_eReturnCode STDYWHL_Init(void)
{
    t_eReturnCode Ret_e;
    t_sLIBQUEUE_QueueCfg queueCfg_s;
    t_uint8 idxMtr_u8;
    t_uint8 idxCfg_u8;

    //---- set to 0 buffer ----//
    Ret_e = SafeMem_memclear(   &g_msgPayloadBuffer_as, 
                                STDYWHL_RX_ELEMENT_SIZE);

    //---- Configure Rx Buffer Queue ----//
    queueCfg_s.bufferHead_pv = (void *)&g_msgPayloadBuffer_as;
    queueCfg_s.bufferSize_u8 = STDYWHL_RX_BUFFER_SIZE;
    queueCfg_s.elementSize_u8 = sizeof(t_sSTDYWHL_msgPayload);
    queueCfg_s.enableOverwrite_b = False;
    Ret_e = LIBQUEUE_Create(&g_RxSoftQueueMngmt_s, queueCfg_s);

    for(idxMtr_u8 = (t_uint8)0U; idxMtr_u8 < (t_uint8)STDYWHL_MOTOR_ID_NB; idxMtr_u8++)
    {
        g_MotorInfo_as[idxMtr_u8].selfId_e = (t_eSTDYWHL_MotorId)idxMtr_u8;
        g_MotorInfo_as[idxMtr_u8].fsmSts_e = STDYWHL_FSM_STS_IDLE;
        g_MotorInfo_as[idxMtr_u8].fsmOpeSts_e = STDYWHL_FSM_OPE_PRE_RUN;
        g_MotorInfo_as[idxMtr_u8].fsmCalibSts_e = STDYWHL_FSM_CALIB_SEND_PHASE_ORDER;
        g_MotorInfo_as[idxMtr_u8].ackSts_e = STDYWHL_ACK_STS_IDLE;
        g_MotorInfo_as[idxMtr_u8].aswInfo.faultID_e = STDYWHL_FAULTID_NO_FAULT;
        g_MotorInfo_as[idxMtr_u8].aswInfo.mtrRet_e = STDYWHL_RETCODE_OK;

        g_MotorInfo_as[idxMtr_u8].setPointInfo_s.ctrlSts_e = STDYWHL_CTRL_STS_OFF;
        g_MotorInfo_as[idxMtr_u8].setPointInfo_s.isReq_b = FALSE;
        g_MotorInfo_as[idxMtr_u8].setPointInfo_s.duration_u32 = 0.0F;
        g_MotorInfo_as[idxMtr_u8].setPointInfo_s.ctrlType_e = STDYWHL_CTRL_TYPE_NB;
        (void)SafeMem_memclear(&g_MotorInfo_as[idxMtr_u8].setPointInfo_s.value_u, (sizeof(t_uSTDYWHL_MotorCmd)));

        (void)SafeMem_memclear(&g_MotorInfo_as[idxMtr_u8].feedbackInfo_s, (sizeof(t_sSTDYWHL_FeedbackInfo)));

        g_MotorInfo_as[idxMtr_u8].cfg_ps = &g_mtrCfg_as[idxMtr_u8];
        g_MotorInfo_as[idxMtr_u8].cfgPrmIntInfo_pas = g_MotorCfgPrmIntInfo_as[idxMtr_u8];
        g_MotorInfo_as[idxMtr_u8].cfgPrmFloatInfo_pas = g_MotorCfgPrmFloatInfo_as[idxMtr_u8];
        g_MotorInfo_as[idxMtr_u8].CmdRcvInfo_pas = &g_IsCmdMotrRcv_as[idxMtr_u8];

        g_MotorInfo_as[idxMtr_u8].isConfigured_b = FALSE;

        for(idxCfg_u8 = (t_uint8)0U; idxCfg_u8 < (t_uint8)STDYWHL_CFGPRM_INT_NB; idxCfg_u8++)
        {
            g_MotorCfgPrmIntInfo_as[idxMtr_u8][idxCfg_u8].currValue_f32 = (t_uint32)0U;
            g_MotorCfgPrmIntInfo_as[idxMtr_u8][idxCfg_u8].state_e = STDYWHL_SOPRM_STATE_IDLE;
        }

        for(idxCfg_u8 = (t_uint8)0U; idxCfg_u8 < (t_uint8)STDYWHL_CFGPRM_FLOAT_NB; idxCfg_u8++)
        {
            g_MotorCfgPrmFloatInfo_as[idxMtr_u8][idxCfg_u8].currValue_f32 = (t_float32)0.0F;
            g_MotorCfgPrmFloatInfo_as[idxMtr_u8][idxCfg_u8].state_e = STDYWHL_SOPRM_STATE_IDLE;
        }
    }

    return Ret_e;
}
/*********************************
 * STDYWHL_Cyclic
 *********************************/
t_eReturnCode STDYWHL_Cyclic(void)
{
    t_eReturnCode Ret_e = RC_OK;

    switch (g_STDYWHL_ModState_e)
    {
        case STATE_CYCLIC_CFG:
        Ret_e = s_STDYWHL_ConfigurationState();
        if(Ret_e == RC_OK)
        {
            g_STDYWHL_ModState_e = STATE_CYCLIC_OPE;
        }
    case STATE_CYCLIC_PREOPE:
        Ret_e = s_STDYWHL_PreOpeState();
        if(Ret_e == RC_OK)
        {
            g_STDYWHL_ModState_e = STATE_CYCLIC_OPE;
        }
    break;
    case STATE_CYCLIC_OPE: 
        Ret_e = s_STDYWHL_OperationalState();
        //---- fault on driver ----//
        if(Ret_e == RC_ERROR_FAULT_DETECTED)
        {
            Ret_e = RC_OK; // OK, not a system error
            g_STDYWHL_ModState_e = STATE_CYCLIC_ERROR;
        }
        if(Ret_e < RC_OK)
        {
            g_STDYWHL_ModState_e = STATE_CYCLIC_ERROR;
        }
    break;    
    case STATE_CYCLIC_ERROR:
        Ret_e = s_STDYWHL_ErrorState();

        //---- try to get back in preope ----//
        if(Ret_e == RC_OK)
        {
            g_STDYWHL_ModState_e = STATE_CYCLIC_PREOPE;
        }
    break;
    case STATE_CYCLIC_BUSY:
    default:
        Ret_e = RC_OK;
        break;
    }
    return Ret_e;
}
/*********************************
 * STDYWHL_GetState
 *********************************/
t_eReturnCode STDYWHL_GetState(   t_eCyclicModState *f_State_pe)
{
    t_eReturnCode Ret_e = RC_OK;

    if(f_State_pe == (t_eCyclicModState *)NULL)
    {
        Ret_e = RC_ERROR_PTR_NULL;
    }
    if(Ret_e == RC_OK)
    {
        *f_State_pe = g_STDYWHL_ModState_e;
    }

    return Ret_e;
}

/*********************************
 * STDYWHL_SetState
 *********************************/
t_eReturnCode STDYWHL_SetState(   t_eCyclicModState f_State_e)
{
    g_STDYWHL_ModState_e = f_State_e;   
    return RC_OK;
}


/*********************************
 * STDYHWHL_Set_MtrConfiguration
 *********************************/
t_eReturnCode STDYHWHL_Set_MtrConfiguration(t_eSTDYWHL_MotorId f_mtrID_e, t_sSTDYWHL_MotorCfg f_mtrCfg_s)
{
    t_eReturnCode Ret_e;

    if(f_mtrID_e >= STDYWHL_MOTOR_ID_NB)
    {
        Ret_e = RC_ERROR_PARAM_INVALID;
        ASSERT((t_uint16)f_mtrID_e);
    }
    else
    {
        Ret_e = SafeMem_memcpy(&g_mtrCfg_as[f_mtrID_e], &f_mtrCfg_s, sizeof(t_sSTDYWHL_MotorCfg));

        if(Ret_e == RC_OK)
        {
            g_MotorInfo_as[f_mtrID_e].isConfigured_b = TRUE;
        }
    }

    return Ret_e;
}

/*********************************
 * STDYWHL_SetState
 *********************************/
t_eReturnCode STDYWHL_Set_MtrSts(t_eSTDYWHL_MotorId f_mtrID_e, t_eSTDYWHL_MtrSts f_mtrSts_e)
{
    t_eReturnCode Ret_e;
    t_sSTDYWHL_MotorInfo * mtrInfo_ps;

    if((f_mtrID_e >= STDYWHL_MOTOR_ID_NB)
    || (f_mtrSts_e >= STDYWHL_MTR_STS_NB))
    {
        Ret_e = RC_ERROR_PARAM_INVALID;
        ASSERT((t_uint16)f_mtrID_e);
    }
    else if(g_MotorInfo_as[f_mtrID_e].isConfigured_b == FALSE)
    {
        Ret_e = RC_ERROR_INSTANCE_NOT_INITIALIZED; 
    }
    else 
    {
        mtrInfo_ps = &g_MotorInfo_as[f_mtrID_e];

        if(f_mtrSts_e == STDYWHL_MTR_STS_OFF)
        {
            Ret_e = RC_OK;
            mtrInfo_ps->reqState_e = f_mtrSts_e; 
        }
        else
        {
            if(mtrInfo_ps->fsmSts_e != STDYWHL_FSM_STS_OPE)
            {
                Ret_e = RC_WARNING_BUSY;
            }
            else
            {
                Ret_e = RC_OK;
                mtrInfo_ps->reqState_e = f_mtrSts_e; 
            }
        }
    }

    return Ret_e;
}

/*********************************
 * STDYWHL_Set_MtrSetPoint
 *********************************/
t_eReturnCode STDYWHL_Set_MtrSetPoint(  t_eSTDYWHL_MotorId f_mtrID_e,
                                        t_eSTDYWHL_CtrlType f_ctrlType_e,
                                        t_uSTDYWHL_MotorCmd f_mtrSetPoint_u)
{
    t_eReturnCode Ret_e;
    t_sSTDYWHL_SetPointInfo * mtrSetPoint_ps;

    if((f_mtrID_e >= STDYWHL_MOTOR_ID_NB)
    || (f_ctrlType_e >= STDYWHL_CTRL_TYPE_NB))
    {
        Ret_e = RC_ERROR_PARAM_INVALID;
        ASSERT((t_uint16)f_mtrID_e);
    }
    else if(g_MotorInfo_as[f_mtrID_e].isConfigured_b == FALSE)
    {
        Ret_e = RC_ERROR_INSTANCE_NOT_INITIALIZED; 
    }
    else if(g_MotorInfo_as[f_mtrID_e].fsmOpeSts_e != STDYWHL_FSM_OPE_RUNNING)
    {
        Ret_e = RC_WARNING_BUSY; 
    }
    else 
    {
        mtrSetPoint_ps = &g_MotorInfo_as[f_mtrID_e].setPointInfo_s;

        Ret_e = SafeMem_memcpy( &mtrSetPoint_ps->value_u, 
                                &f_mtrSetPoint_u,
                                sizeof(t_uSTDYWHL_MotorCmd));
        if(Ret_e == RC_OK)
        {
            mtrSetPoint_ps->ctrlType_e = f_ctrlType_e;
            mtrSetPoint_ps->isReq_b = TRUE;

            if(mtrSetPoint_ps->ctrlSts_e == STDYWHL_CTRL_STS_OFF)
            {
                mtrSetPoint_ps->ctrlSts_e = STDYWHL_CTRL_STS_ON;
            }
        }
    }

    return Ret_e;
}

/*********************************
 * STDYWHL_Get_MtrSts
 *********************************/
t_eReturnCode STDYWHL_Get_MtrSts(t_eSTDYWHL_MotorId f_mtrID_e, t_eSTDYWHL_MtrSts *f_mtrSts_pe)
{
    t_eReturnCode Ret_e;
    t_sSTDYWHL_MotorInfo * mtrInfo_ps;

    if(f_mtrID_e >= STDYWHL_MOTOR_ID_NB)
    {
        Ret_e = RC_ERROR_PARAM_INVALID;
        ASSERT((t_uint16)f_mtrID_e);
    }
    else if(f_mtrSts_pe == NULL)
    {
        Ret_e = RC_ERROR_PTR_NULL;
        ASSERT((t_uint16)0);
    }
    else if(g_MotorInfo_as[f_mtrID_e].isConfigured_b == FALSE)
    {
        Ret_e = RC_ERROR_INSTANCE_NOT_INITIALIZED; 
    }
    else 
    {
        mtrInfo_ps = &g_MotorInfo_as[f_mtrID_e];

        switch(mtrInfo_ps->fsmOpeSts_e)
        {
            case STDYWHL_FSM_OPE_WAIT_STOP_ACK:
            case STDYWHL_FSM_OPE_RUNNING:
                *f_mtrSts_pe = STDYWHL_MTR_STS_ON_CTRL;
            break;
            case STDYWHL_FSM_OPE_CALIBRATION:
                *f_mtrSts_pe = STDYWHL_MTR_STS_ON_CALIB;
            break;
            case STDYWHL_FSM_OPE_WAIT_START_ACK:
            case STDYWHL_FSM_OPE_PRE_RUN:
            default:
                *f_mtrSts_pe = STDYWHL_MTR_STS_OFF;
        }
    }

    return Ret_e;
}

/*********************************
 * STDYWHL_Get_MtrSetPoint
 *********************************/
t_eReturnCode STDYWHL_Get_MtrSetPoint(  t_eSTDYWHL_MotorId f_mtrID_e,
                                        t_eSTDYWHL_CtrlType * f_ctrlType_pe,
                                        t_uSTDYWHL_MotorCmd * f_mtrSetPoint_pu)
{
    t_eReturnCode Ret_e;
    t_sSTDYWHL_SetPointInfo * mtrSetPoint_ps;

    if(f_mtrID_e >= STDYWHL_MOTOR_ID_NB)
    {
        Ret_e = RC_ERROR_PARAM_INVALID;
        ASSERT((t_uint16)f_mtrID_e);
    }
    else if((f_mtrSetPoint_pu == NULL)
    ||      (f_ctrlType_pe == NULL ))
    {
        Ret_e = RC_ERROR_PTR_NULL;
        ASSERT((t_uint16)0);
    }
    else if(g_MotorInfo_as[f_mtrID_e].isConfigured_b == FALSE)
    {
        Ret_e = RC_ERROR_INSTANCE_NOT_INITIALIZED; 
    }
    else if(g_MotorInfo_as[f_mtrID_e].fsmOpeSts_e != STDYWHL_FSM_OPE_RUNNING)
    {
        Ret_e = RC_WARNING_BUSY; 
    }
    else 
    {
        mtrSetPoint_ps = &g_MotorInfo_as[f_mtrID_e].setPointInfo_s;

        *f_ctrlType_pe = mtrSetPoint_ps->ctrlType_e;

        if(mtrSetPoint_ps->ctrlSts_e == STDYWHL_CTRL_STS_ON)
        {
            Ret_e = SafeMem_memcpy( f_mtrSetPoint_pu, 
                                    &mtrSetPoint_ps->value_u,
                                    sizeof(t_uSTDYWHL_MotorCmd));
        }
        else 
        {
            Ret_e = SafeMem_memclear(   f_mtrSetPoint_pu, 
                                        sizeof(t_uSTDYWHL_MotorCmd));
        }
    }

    return Ret_e;
}

/*********************************
 * STDYWHL_Get_MtrFeedbackValue
 *********************************/
t_eReturnCode STDYWHL_Get_MtrFeedbackValue( t_eSTDYWHL_MotorId f_mtrID_e,
                                                t_float32 * f_temperature_pf32,
                                                t_float32 * f_velocity_prads,
                                                t_float32 * f_position_prad,
                                                t_float32 * f_torque_pnm)
{
    t_eReturnCode Ret_e;
    t_sSTDYWHL_FeedbackInfo * mtrfeedback_ps;

    if(f_mtrID_e >= STDYWHL_MOTOR_ID_NB)
    {
        Ret_e = RC_ERROR_PARAM_INVALID;
        ASSERT((t_uint16)f_mtrID_e);
    }
    else if(g_MotorInfo_as[f_mtrID_e].fsmOpeSts_e != STDYWHL_FSM_OPE_RUNNING)
    {
        Ret_e = RC_WARNING_BUSY; 
    }
    else 
    {
        Ret_e = RC_OK;
        mtrfeedback_ps = &g_MotorInfo_as[f_mtrID_e].feedbackInfo_s;

        if(f_position_prad != NULL)
        {
            *f_position_prad = mtrfeedback_ps->position_rad;
        }
        if(f_velocity_prads != NULL)
        {
            *f_velocity_prads = mtrfeedback_ps->velocity_rads;
        }
        if(f_torque_pnm != NULL)
        {
            *f_torque_pnm = mtrfeedback_ps->torque_nm;
        }
        if(f_temperature_pf32 != NULL)
        {
            *f_temperature_pf32 = mtrfeedback_ps->temperature_f32;
        }
    }

    return Ret_e;
}
//********************************************************************************
//                      Local functions - Implementation
//********************************************************************************

/*********************************
 * STDYWHL_OperationnalState
 *********************************/
static t_eReturnCode s_STDYWHL_OperationalState(void)
{
    t_eReturnCode Ret_e = RC_OK;

    //---- 1- treat driver msg ----//
    for(t_uint8 idxMsg_u8 = 0U ;
        (idxMsg_u8 < STDYWHL_MSG_TREAT_ELEM_MAX)
    &&  (Ret_e == RC_OK) ; 
    idxMsg_u8++)
    {
        t_sSTDYWHL_msgPayload msgPayload_s;

        Ret_e = LIBQUEUE_ReadElement(   &g_RxSoftQueueMngmt_s,
                                        &msgPayload_s,
                                        sizeof(t_sSTDYWHL_msgPayload));
        if(Ret_e == RC_OK)
        {
            Ret_e = s_STDYWHL_RequestInterpreter(msgPayload_s);
        }
    }

    for(t_uint8 idxMtr_u8 = 0U; 
    (idxMtr_u8 < (t_uint8)STDYWHL_MOTOR_ID_NB) 
    && (Ret_e >= RC_OK) ;  
    idxMtr_u8++)
    {
        Ret_e = s_STDHYWHL_MtrStateMachine(&g_MotorInfo_as[idxMtr_u8]);
        
    }
    
   return Ret_e;
}

/*********************************
 * s_STDYWHL_PreOpeState
 *********************************/
static t_eReturnCode s_STDYWHL_PreOpeState(void)
{
    return RC_OK;
}

/*********************************
 * s_STDYWHL_ErrorState
 *********************************/
static t_eReturnCode s_STDYWHL_ErrorState(void)
{
    return RC_OK;
}

/*********************************
 * s_STDYWHL_PreOpeState
 *********************************/
static t_eReturnCode s_STDYWHL_ConfigurationState(void)
{
    t_eReturnCode Ret_e;

    t_sFMKFDCAN_RxItemEventCfg rxItemEvnCfg_s = {
        .ItemId_s.Identifier_u32 = STDYWHL_CAN_ID_COMMON,
        .ItemId_s.FramePurpose_e = FMKFDCAN_FRAME_PURPOSE_DATA,
        .ItemId_s.IdType_e = FMKFDCAN_IDTYPE_STANDARD,
        .Dlc_e = FMKFDCAN_DLC_8,
        .maskId_u32 = STDYWHL_CAN_ID_MASK,
        .callback_cb = s_STDYWHL_CanRcvCallback
    };

    Ret_e = FMKFDCAN_ConfigureRxItemEvent(STDYWHL_CAN_NODE_ID, rxItemEvnCfg_s);

    return Ret_e;
}

/*********************************
 * s_STDYWHL_PerformDiagnostic
 *********************************/
static t_eReturnCode s_STDYWHL_PerformDiagnostic(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps)
{
    t_eReturnCode Ret_e;
    t_uint32 currentTime_u32;

    if(f_mtrInfo_ps == NULL)
    {
        Ret_e = RC_ERROR_PTR_NULL;
        FMKSRL_LOG("[STDYWHL] : OPE_RUNNING null motor pointer");
        ASSERT((t_uint16)0);
    }
    else 
    {
        if(f_mtrInfo_ps->fsmSts_e != STDYWHL_FSM_STS_IDLE)
        {
            //--- update fault status ----//
            Ret_e = s_STDYWHL_SendCmd(  f_mtrInfo_ps->selfId_e,
                                        STDYWHL_CMD_PRM_STS_GET_FAULT,
                                        NULL);

            //---- check preivous fault ID ----//
            if(f_mtrInfo_ps->aswInfo.faultID_e != STDYWHL_FAULTID_NO_FAULT)
            {
                Ret_e = RC_ERROR_FAULT_DETECTED;
            }               
            
            //---- check absence ---//
            FMKCPU_GetTick(&currentTime_u32);
            if((currentTime_u32 - g_lastCmdRcvTime_u32) > STDYWHL_RX_TIMEOUT_MS)
            {
                f_mtrInfo_ps->aswInfo.faultID_e = STDYWHL_FAULTID_ABSENCE;
                Ret_e = RC_ERROR_FAULT_DETECTED;
            }

            //---- check mtr retcode ----//
            if((f_mtrInfo_ps->aswInfo.mtrRet_e != STDYWHL_RETCODE_OK)
            && (f_mtrInfo_ps->aswInfo.mtrRet_e != STDYWHL_RETCODE_WAITING))
            {
                if(f_mtrInfo_ps->aswInfo.faultID_e == STDYWHL_FAULTID_NO_FAULT)
                {
                    f_mtrInfo_ps->aswInfo.faultID_e = STDYWHL_FAULTID_MSG_ERROR;
                }
                Ret_e = RC_ERROR_FAULT_DETECTED;
            }
        }
        else 
        {
            Ret_e = RC_OK;
        }
    }

    return Ret_e;
}

/*********************************
 * s_STDHYWHL_MtrStateMachine
 *********************************/
static t_eReturnCode s_STDHYWHL_MtrStateMachine(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps)
{
    t_eReturnCode Ret_e;

    if(f_mtrInfo_ps == NULL)
    {
        Ret_e = RC_ERROR_PTR_NULL;
        ASSERT((t_uint16)0);
    }
    else 
    {
        Ret_e = s_STDYWHL_PerformDiagnostic(f_mtrInfo_ps);     
        if(Ret_e >= RC_OK)
        {
            switch(f_mtrInfo_ps->fsmSts_e)
            {
                case STDYWHL_FSM_STS_IDLE:
                    Ret_e = s_STDYWHL_FsmMtr_Idle(f_mtrInfo_ps);
                    if(Ret_e == RC_OK)
                    {
                        f_mtrInfo_ps->fsmSts_e = STDYWHL_FSM_STS_READ_CFG;
                    }
                break;
                case STDYWHL_FSM_STS_READ_CFG:
                    Ret_e = s_STDYWHL_FsmMtr_ReadCfg(f_mtrInfo_ps);
                    if(Ret_e == RC_OK)
                    {
                        f_mtrInfo_ps->fsmSts_e = STDYWHL_FSM_STS_APPLY_CFG;
                    }
                break;
                case STDYWHL_FSM_STS_APPLY_CFG:
                    Ret_e = s_STDYWHL_FsmMtr_ApplyCfg(f_mtrInfo_ps);
                    if(Ret_e == RC_OK)
                    {
                        f_mtrInfo_ps->fsmSts_e = STDYWHL_FSM_STS_READY;
                    }
                break;
                case STDYWHL_FSM_STS_READY:
                    Ret_e = s_STDYWHL_FsmMtr_Ready(f_mtrInfo_ps);
                    if(Ret_e == RC_OK)
                    {
                        f_mtrInfo_ps->fsmSts_e = STDYWHL_FSM_STS_OPE;
                        f_mtrInfo_ps->fsmOpeSts_e = STDYWHL_FSM_OPE_PRE_RUN;
                    }
                break;
                case STDYWHL_FSM_STS_OPE:
                    Ret_e = s_STDYWHL_FsmMtr_Operational(f_mtrInfo_ps);
                break;
                default:
                    ASSERT((t_uint16)f_mtrInfo_ps->fsmSts_e);
                    f_mtrInfo_ps->fsmSts_e = STDYWHL_FSM_STS_IDLE;
            }
        }
    }

    return Ret_e;
}

/*********************************
 * s_STDYWHL_FsmMtr_Idle
 *********************************/
static t_eReturnCode s_STDYWHL_FsmMtr_Idle(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps)
{
    t_eReturnCode Ret_e;

    //---- transition are made as soon as 
    //      the motor has been configured ----//
    if(f_mtrInfo_ps->isConfigured_b == TRUE)
    {
        Ret_e = RC_OK;
    }
    else 
    {
        Ret_e = RC_WARNING_PENDING;
    }

    return Ret_e;
}

/*********************************
 * s_STDYWHL_FsmMtr_ReadCfg
 *********************************/
static t_eReturnCode s_STDYWHL_FsmMtr_ReadCfg(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps)
{
    t_eReturnCode Ret_e;
    t_uSTDYWHL_CmdValue cmdValue_u;
    t_uint8 idxCfg_u8;

    Ret_e = RC_OK;
    if(f_mtrInfo_ps == (t_sSTDYWHL_MotorInfo *)NULL)
    {
        Ret_e = RC_ERROR_PTR_NULL;
    }
    else
    {
        (void)SafeMem_memclear(&cmdValue_u, sizeof(cmdValue_u));

        for(idxCfg_u8 = (t_uint8)0U;
            (idxCfg_u8 < (t_uint8)STDYWHL_CFGPRM_INT_NB) && (Ret_e == RC_OK);
            idxCfg_u8++)
        {
            if(f_mtrInfo_ps->cfgPrmIntInfo_pas[idxCfg_u8].state_e == STDYWHL_SOPRM_STATE_WAIT_GET_ACK)
            {
                Ret_e = RC_WARNING_PENDING;
            }
            else if(f_mtrInfo_ps->cfgPrmIntInfo_pas[idxCfg_u8].state_e != STDYWHL_SOPRM_STATE_APPLIED)
            {
                cmdValue_u.retrieveCfg_s.cfgID_u8 = c_STDYWHYL_CfgPrmIntID_au8[idxCfg_u8];
                cmdValue_u.retrieveCfg_s.cfgType_u8 = STDYWHL_CFGTYPE_INTEGER;

                Ret_e = s_STDYWHL_SendCmd(f_mtrInfo_ps->selfId_e,
                                          STDYWHL_CMD_CFG_RETRIEVE_CFG,
                                          &cmdValue_u);
                if(Ret_e == RC_OK)
                {
                    f_mtrInfo_ps->cfgPrmIntInfo_pas[idxCfg_u8].state_e = STDYWHL_SOPRM_STATE_WAIT_GET_ACK;
                    Ret_e = RC_WARNING_PENDING;
                }
            }
        }

        if(Ret_e == RC_OK)
        {
            for(idxCfg_u8 = (t_uint8)0U;
                (idxCfg_u8 < (t_uint8)STDYWHL_CFGPRM_FLOAT_NB) && (Ret_e == RC_OK);
                idxCfg_u8++)
            {
                if(f_mtrInfo_ps->cfgPrmFloatInfo_pas[idxCfg_u8].state_e == STDYWHL_SOPRM_STATE_WAIT_GET_ACK)
                {
                    Ret_e = RC_WARNING_PENDING;
                }
                else if(f_mtrInfo_ps->cfgPrmFloatInfo_pas[idxCfg_u8].state_e != STDYWHL_SOPRM_STATE_APPLIED)
                {
                    cmdValue_u.retrieveCfg_s.cfgID_u8 = c_STDYWHYL_CfgPrmFloatID_au8[idxCfg_u8];
                    cmdValue_u.retrieveCfg_s.cfgType_u8 = STDYWHL_CFGTYPE_FLOAT;

                    Ret_e = s_STDYWHL_SendCmd(f_mtrInfo_ps->selfId_e,
                                              STDYWHL_CMD_CFG_RETRIEVE_CFG,
                                              &cmdValue_u);
                    if(Ret_e == RC_OK)
                    {
                        f_mtrInfo_ps->cfgPrmFloatInfo_pas[idxCfg_u8].state_e = STDYWHL_SOPRM_STATE_WAIT_GET_ACK;
                        Ret_e = RC_WARNING_PENDING;
                    }
                }
            }
        }
    }

    return Ret_e;
}

/*********************************
 * s_STDYWHL_FsmMtr_ApplyCfg
 *********************************/
static t_eReturnCode s_STDYWHL_FsmMtr_ApplyCfg(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps)
{
    t_eReturnCode Ret_e;
    t_sSTDYWHL_CfgPrmInfo * intPrmInfo_pas;
    t_uint8 idxCfg_u8;
    t_uint32 prmTarget_u32;
    t_bool isPrmManaged_b;

    Ret_e = RC_OK;
    if(f_mtrInfo_ps == (t_sSTDYWHL_MotorInfo *)NULL)
    {
        Ret_e = RC_ERROR_PTR_NULL;
        ASSERT((t_uint16)0);
    }
    else
    {
        //---- check configuration ----//
        if((f_mtrInfo_ps->cfg_ps->sendPrm_b == FALSE)
        && (f_mtrInfo_ps->cfg_ps->sendCtrlGains_b == FALSE))
        {
            Ret_e = RC_OK;
        }
        else 
        {
            intPrmInfo_pas = f_mtrInfo_ps->cfgPrmIntInfo_pas;

            for(idxCfg_u8 = (t_uint8)0U;
                (idxCfg_u8 < (t_uint8)STDYWHL_CFGPRM_INT_NB) && (Ret_e == RC_OK);
                idxCfg_u8++)
            {
                if(intPrmInfo_pas[idxCfg_u8].state_e == STDYWHL_SOPRM_STATE_WAIT_APPLY_ACK)
                {
                    Ret_e = RC_WARNING_PENDING;
                }
                else
                {
                    prmTarget_u32 = (t_uint32)0U;
                    isPrmManaged_b = FALSE;

                    switch((t_eSTDYWHL_CfgPrmIntId)idxCfg_u8)
                    {
                        case STDYWHL_CFGPRM_INT_POLE_PAIRS:
                            isPrmManaged_b = f_mtrInfo_ps->cfg_ps->sendPrm_b;
                            prmTarget_u32 = (t_uint32)f_mtrInfo_ps->cfg_ps->polePairs_u16;
                        break;
                        case STDYWHL_CFGPRM_INT_RATED_CURRENT_A:
                            isPrmManaged_b = f_mtrInfo_ps->cfg_ps->sendPrm_b;
                            prmTarget_u32 = (t_uint32)f_mtrInfo_ps->cfg_ps->ratedCurrent_A;
                        break;
                        case STDYWHL_CFGPRM_INT_MAX_SPEED_RPM:
                            isPrmManaged_b = f_mtrInfo_ps->cfg_ps->sendPrm_b;
                            prmTarget_u32 = (t_uint32)f_mtrInfo_ps->cfg_ps->velMax_rpm;
                        break;
                        case STDYWHL_CFGPRM_INT_PWM_FREQUENCY_HZ:
                            isPrmManaged_b = f_mtrInfo_ps->cfg_ps->sendPrm_b;
                            prmTarget_u32 = f_mtrInfo_ps->cfg_ps->pwmFrequency_Hz;
                        break;
                        case STDYWHL_CFGPRM_INT_DEFAULT_KP_SPEED_LOOP:
                            isPrmManaged_b = f_mtrInfo_ps->cfg_ps->sendCtrlGains_b;
                            prmTarget_u32 = (t_uint32)f_mtrInfo_ps->cfg_ps->kpVel;
                        break;
                        case STDYWHL_CFGPRM_INT_DEFAULT_KI_SPEED_LOOP:
                            isPrmManaged_b = f_mtrInfo_ps->cfg_ps->sendCtrlGains_b;
                            prmTarget_u32 = (t_uint32)f_mtrInfo_ps->cfg_ps->kiVel;
                        break;
                        case STDYWHL_CFGPRM_INT_DEFAULT_KP_POSITION_LOOP:
                            isPrmManaged_b = f_mtrInfo_ps->cfg_ps->sendCtrlGains_b;
                            prmTarget_u32 = (t_uint32)f_mtrInfo_ps->cfg_ps->kpPos;
                        break;
                        case STDYWHL_CFGPRM_INT_DEFAULT_KI_POSITION_LOOP:
                            isPrmManaged_b = f_mtrInfo_ps->cfg_ps->sendCtrlGains_b;
                            prmTarget_u32 = (t_uint32)f_mtrInfo_ps->cfg_ps->kiPos;
                        break;
                        case STDYWHL_CFGPRM_INT_DEFAULT_KD_POSITION_LOOP:
                            isPrmManaged_b = f_mtrInfo_ps->cfg_ps->sendCtrlGains_b;
                            prmTarget_u32 = (t_uint32)f_mtrInfo_ps->cfg_ps->kdPos;
                        break;
                        case STDYWHL_CFGPRM_INT_GEAR_RATIO:
                            isPrmManaged_b = f_mtrInfo_ps->cfg_ps->sendPrm_b;
                            prmTarget_u32 = (t_uint32)f_mtrInfo_ps->cfg_ps->gearRatio_u8;
                        break;
                        case STDYWHL_CFGPRM_INT_OVER_VOLTAGE_THRESHOLD_V:
                            isPrmManaged_b = f_mtrInfo_ps->cfg_ps->sendPrm_b;
                            prmTarget_u32 = (t_uint32)f_mtrInfo_ps->cfg_ps->overVoltage_V;
                        break;
                        case STDYWHL_CFGPRM_INT_UNDER_VOLTAGE_THRESHOLD_V:
                            isPrmManaged_b = f_mtrInfo_ps->cfg_ps->sendPrm_b;
                            prmTarget_u32 = (t_uint32)f_mtrInfo_ps->cfg_ps->underVoltage_V;
                        break;
                        case STDYWHL_CFGPRM_INT_RATED_VOLTAGE_V:
                        case STDYWHL_CFGPRM_INT_DEFAULT_KP_CURRENT_LOOP:
                        case STDYWHL_CFGPRM_INT_DEFAULT_KI_CURRENT_LOOP:
                        case STDYWHL_CFGPRM_INT_CAN_ID:
                        case STDYWHL_CFGPRM_INT_HOST_MASTER_CAN_ID:
                        case STDYWHL_CFGPRM_INT_ZERO_POSITION_OUTPUT_SHAFT:
                        case STDYWHL_CFGPRM_INT_POWER_OFF_POSITION_OUTPUT_SHAFT:
                        case STDYWHL_CFGPRM_INT_CAN_BAUD_RATE:
                        case STDYWHL_CFGPRM_INT_DEFAULT_KP_FLUX_WEAKENING:
                        case STDYWHL_CFGPRM_INT_DEFAULT_KI_FLUX_WEAKENING:
                        case STDYWHL_CFGPRM_INT_OVER_TEMPERATURE_THRESHOLD:
                        case STDYWHL_CFGPRM_INT_PROTOCOL_OVER_CAN:
                        case STDYWHL_CFGPRM_INT_NB:
                        default:
                        break;
                    }

                    if((isPrmManaged_b == TRUE)
                    && ((intPrmInfo_pas[idxCfg_u8].state_e != STDYWHL_SOPRM_STATE_APPLIED)
                    || (intPrmInfo_pas[idxCfg_u8].currValue_f32 != (t_float32)prmTarget_u32)))
                    {
                        Ret_e = s_STDYWHL_SendCfgPrm(  f_mtrInfo_ps->selfId_e,
                                                        (t_eSTDYWHL_CfgPrmIntId)idxCfg_u8,
                                                        prmTarget_u32);
                        if(Ret_e == RC_OK)
                        {
                            Ret_e = RC_WARNING_PENDING;
                        }
                    }
                }
            }
        }
    }

    return Ret_e;
}

/*********************************
 * s_STDYWHL_FsmMtr_Ready
 *********************************/
static t_eReturnCode s_STDYWHL_FsmMtr_Ready(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps)
{
    t_eReturnCode Ret_e;

    if(f_mtrInfo_ps->reqState_e != STDYWHL_MTR_STS_OFF)
    {
        if((f_mtrInfo_ps->aswInfo.mtrRet_e == STDYWHL_RETCODE_OK)
        && (f_mtrInfo_ps->aswInfo.faultID_e == STDYWHL_FAULTID_NO_FAULT))
        {
            Ret_e = RC_OK;
        }
        else 
        {
            Ret_e = RC_WARNING_PENDING;
            ASSERT((t_uint16)f_mtrInfo_ps->aswInfo.mtrRet_e);
        }
    }
    else 
    {
        Ret_e = RC_WARNING_PENDING;
    }

    return Ret_e;
}

/*********************************
 * s_STDYWHL_FsmMtr_Operational
 *********************************/
static t_eReturnCode s_STDYWHL_FsmMtr_Operational(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps)
{
    t_eReturnCode Ret_e;

    if(f_mtrInfo_ps == NULL)
    {
        Ret_e = RC_ERROR_PTR_NULL;
        ASSERT((t_uint16)0);
    }
    else 
    {        
        switch(f_mtrInfo_ps->fsmOpeSts_e)
        {
            case STDYWHL_FSM_OPE_PRE_RUN:
                Ret_e = s_STDYWHL_FsmMtr_Ope_PreRun(f_mtrInfo_ps);
                if(Ret_e == RC_OK)
                {
                    f_mtrInfo_ps->fsmOpeSts_e = STDYWHL_FSM_OPE_WAIT_START_ACK;
                }
            break;
            case STDYWHL_FSM_OPE_WAIT_START_ACK:
                Ret_e = s_STDYWHL_FsmMtr_Ope_WaitStartAck(f_mtrInfo_ps);
                if(Ret_e == RC_OK)
                {
                    if(f_mtrInfo_ps->reqState_e == STDYWHL_MTR_STS_ON_CTRL)
                    {
                        f_mtrInfo_ps->fsmOpeSts_e = STDYWHL_FSM_OPE_RUNNING;
                    }
                    else if(f_mtrInfo_ps->reqState_e == STDYWHL_MTR_STS_ON_CALIB)
                    {
                        f_mtrInfo_ps->fsmOpeSts_e = STDYWHL_FSM_OPE_CALIBRATION;
                        f_mtrInfo_ps->fsmCalibSts_e = STDYWHL_FSM_CALIB_SEND_PHASE_ORDER;
                    }
                    else 
                    {
                        Ret_e = RC_ERROR_WRONG_STATE;
                        ASSERT((t_uint16)0);
                    }
                }
                else if(Ret_e == RC_WARNING_LIMIT_REACHED)
                {
                    f_mtrInfo_ps->fsmOpeSts_e = STDYWHL_FSM_OPE_POST_RUN;
                }
            break;
            case STDYWHL_FSM_OPE_RUNNING:
                //---- check transition first ----//
                if(f_mtrInfo_ps->reqState_e == STDYWHL_MTR_STS_OFF)
                {
                    Ret_e = RC_OK;
                    f_mtrInfo_ps->fsmOpeSts_e = STDYWHL_FSM_OPE_POST_RUN;
                }
                else if(f_mtrInfo_ps->reqState_e == STDYWHL_MTR_STS_ON_CALIB)
                {
                    Ret_e = RC_OK;
                    f_mtrInfo_ps->fsmOpeSts_e = STDYWHL_FSM_OPE_CALIBRATION;
                    f_mtrInfo_ps->fsmCalibSts_e = STDYWHL_FSM_CALIB_SEND_PHASE_ORDER;
                }
                else 
                {
                    Ret_e = s_STDYWHL_FsmMtr_Ope_Running(f_mtrInfo_ps);
                }
            break;
            case STDYWHL_FSM_OPE_CALIBRATION:
                Ret_e = s_STDYWHL_FsmMtr_Ope_Calibration(f_mtrInfo_ps);
                if(Ret_e == RC_OK)
                {
                    f_mtrInfo_ps->fsmOpeSts_e = STDYWHL_FSM_OPE_POST_RUN;
                }
            break;
            case STDYWHL_FSM_OPE_POST_RUN:
                Ret_e = s_STDYWHL_FsmMtr_Ope_PostRun(f_mtrInfo_ps);
                if(Ret_e == RC_OK)
                {
                    f_mtrInfo_ps->fsmOpeSts_e = STDYWHL_FSM_OPE_WAIT_STOP_ACK;
                }
            break;
            case STDYWHL_FSM_OPE_WAIT_STOP_ACK:
                Ret_e = s_STDYWHL_FsmMtr_Ope_WaitStopAck(f_mtrInfo_ps);
                if(Ret_e == RC_OK)
                {
                    f_mtrInfo_ps->fsmSts_e = STDYWHL_FSM_STS_READY;
                    f_mtrInfo_ps->fsmOpeSts_e = STDYWHL_FSM_OPE_PRE_RUN;
                }
                else if(Ret_e == RC_WARNING_LIMIT_REACHED)
                {
                    Ret_e = RC_ERROR_FAULT_DETECTED; 
                }
            break;
            default:
                ASSERT((t_uint16)f_mtrInfo_ps->fsmOpeSts_e);
                f_mtrInfo_ps->fsmOpeSts_e = STDYWHL_FSM_OPE_PRE_RUN;
            break;
        }
    }

    return Ret_e;
}

/*********************************
 * s_STDYWHL_FsmMtr_Ope_PreRun
 *********************************/
static t_eReturnCode s_STDYWHL_FsmMtr_Ope_PreRun(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps)
{
    t_eReturnCode Ret_e;

    if(f_mtrInfo_ps == NULL)
    {
        Ret_e = RC_ERROR_PTR_NULL;
        ASSERT((t_uint16)0);
    }
    else 
    {
        if((f_mtrInfo_ps->reqState_e == STDYWHL_MTR_STS_ON_CTRL)
        || (f_mtrInfo_ps->reqState_e == STDYWHL_MTR_STS_ON_CALIB))
        {
            Ret_e = s_STDYWHL_SendCmd(  f_mtrInfo_ps->selfId_e,
                                        STDYWHL_CMD_CTRL_START_MTR,
                                        NULL);
            if(Ret_e == RC_OK)
            {
                f_mtrInfo_ps->fsmOpeSts_e = STDYWHL_FSM_OPE_WAIT_START_ACK;
            }
            else 
            {
                ASSERT((t_uint16)Ret_e);
            }
        }
        else 
        {
            f_mtrInfo_ps->fsmSts_e = STDYWHL_FSM_STS_READY;
        }
    }
    return Ret_e;
}

/*********************************
 * s_STDYWHL_FsmMtr_Ope_WaitStartAck
 *********************************/
static t_eReturnCode s_STDYWHL_FsmMtr_Ope_WaitStartAck(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps)
{
    t_eReturnCode Ret_e;
    t_uint32 currentTime_u32;
    t_sSTDYWHL_CmdTimeStamp * cmdInfo_ps;

    if(f_mtrInfo_ps == NULL)
    {
        Ret_e = RC_ERROR_PTR_NULL;
        ASSERT((t_uint16)0);
    }
    else 
    {
        FMKCPU_GetTick(&currentTime_u32);
        cmdInfo_ps = &f_mtrInfo_ps->CmdRcvInfo_pas[STDYWHL_CMD_CTRL_START_MTR];

        if((currentTime_u32 - cmdInfo_ps->timeWait_u32) > STDYWHL_RX_TIMEOUT_MS)
        {
            if(f_mtrInfo_ps->errorCb_pcb != (t_cbSTDYWHL_ErrorCallback *)NULL_FUNCTION)
            {
                f_mtrInfo_ps->errorCb_pcb(f_mtrInfo_ps->selfId_e, STDYWHL_FAULTID_ABSENCE);
            }
            f_mtrInfo_ps->aswInfo.faultID_e = STDYWHL_FAULTID_ABSENCE;
            Ret_e = RC_WARNING_LIMIT_REACHED;
        }
        else if(cmdInfo_ps->isRcv_b == TRUE)
        {
            if(f_mtrInfo_ps->aswInfo.mtrRet_e == STDYWHL_RETCODE_OK)
            {
                Ret_e = RC_OK;
            }
            else 
            {
                Ret_e = RC_ERROR_WRONG_RESULT;
                ASSERT((t_uint16)0);
            }
        }
    }
    return Ret_e;
}

/*********************************
 * s_STDYWHL_FsmMtr_Ope_Running
 *********************************/
static t_eReturnCode s_STDYWHL_FsmMtr_Ope_Running(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps)
{
    t_eReturnCode Ret_e;
    t_sSTDYWHL_SetPointInfo * setpoint_ps;
    t_sSTDYWHL_FeedbackInfo * feedback_ps;
    t_eSTDYWHL_FrameCmd cmdID_e;
    t_uSTDYWHL_CmdValue cmdValue_u;
    t_float32 cmdValue_f32;
    t_float32 limitMax_f32;
    t_float32 absValue_f32;
    t_float32 trqConstant_f32;
    t_float32 trqLimit_f32;
    t_float32 gearRatio_f32;
    t_float32 rpmToRads_f32;
    t_float32 speedLimitRads_f32;
    t_bool isCmdToSend_b;
    union
    {
        t_float32 f32;
        t_uint32 u32;
    } conv_u;

    Ret_e = RC_OK;
    if(f_mtrInfo_ps == NULL)
    {
        Ret_e = RC_ERROR_PTR_NULL;
        ASSERT((t_uint16)0);
    }
    else
    {
        setpoint_ps = &f_mtrInfo_ps->setPointInfo_s;
        feedback_ps = &f_mtrInfo_ps->feedbackInfo_s;
        isCmdToSend_b = FALSE;
        cmdID_e = STDYWHL_CMD_NB;
        rpmToRads_f32 = 0.104719755F;  /* 2*pi/60 */
        speedLimitRads_f32 = 0.0F;
        (void)SafeMem_memclear(&cmdValue_u, sizeof(cmdValue_u));

        if(setpoint_ps->isReq_b == TRUE)
        {
            switch(setpoint_ps->ctrlType_e)
            {
                case STDYWHL_CTRL_TYPE_VELOCITY:
                    cmdValue_f32 = setpoint_ps->value_u.velocity_f32;
                    limitMax_f32 = (t_float32)f_mtrInfo_ps->cfg_ps->velMax_rpm;
                    if(limitMax_f32 > 0.0F)
                    {
                        if(cmdValue_f32 > limitMax_f32)
                        {
                            cmdValue_f32 = limitMax_f32;
                            Ret_e = RC_WARNING_LIMIT_REACHED;
                        }
                        else if(cmdValue_f32 < (-limitMax_f32))
                        {
                            cmdValue_f32 = -limitMax_f32;
                            Ret_e = RC_WARNING_LIMIT_REACHED;
                        }
                    }
                    cmdID_e = STDYWHL_CMD_CTRL_SPEED_CTRL;
                    conv_u.f32 = cmdValue_f32;
                    cmdValue_u.speedCtrl_s.speed_u32 = conv_u.u32;
                    cmdValue_u.speedCtrl_s.duration_u32 = STDYWHL_SPDCTRL_DURATION_MS;
                    isCmdToSend_b = TRUE;
                break;

                case STDYWHL_CTRL_TYPE_POSITION:
                    cmdValue_f32 = setpoint_ps->value_u.position_f32;
                    if((f_mtrInfo_ps->cfg_ps->enableSoftLimits_b == TRUE)
                    && (f_mtrInfo_ps->cfg_ps->posMin_rad <= f_mtrInfo_ps->cfg_ps->posMax_rad))
                    {
                        if(cmdValue_f32 > f_mtrInfo_ps->cfg_ps->posMax_rad)
                        {
                            cmdValue_f32 = f_mtrInfo_ps->cfg_ps->posMax_rad;
                            Ret_e = RC_WARNING_LIMIT_REACHED;
                        }
                        else if(cmdValue_f32 < f_mtrInfo_ps->cfg_ps->posMin_rad)
                        {
                            cmdValue_f32 = f_mtrInfo_ps->cfg_ps->posMin_rad;
                            Ret_e = RC_WARNING_LIMIT_REACHED;
                        }
                    }
                    cmdID_e = STDYWHL_CMD_CTRL_POS_CTRL;
                    conv_u.f32 = cmdValue_f32;
                    cmdValue_u.positionCtrl_s.position_u32 = conv_u.u32;
                    cmdValue_u.positionCtrl_s.duration_u32 = STDYWHL_POSCTRL_DURATION_MS;
                    isCmdToSend_b = TRUE;
                break;

                case STDYWHL_CTRL_TYPE_TORQUE:
                    cmdValue_f32 = setpoint_ps->value_u.torque_f32;
                    if(f_mtrInfo_ps->cfg_ps->enableTorqueLimit_b == TRUE)
                    {
                        trqConstant_f32 = f_mtrInfo_ps->cfgPrmFloatInfo_pas[STDYWHL_CFGPRM_FLOAT_TORQUE_CONSTANT_NM_A].currValue_f32;
                        gearRatio_f32 = f_mtrInfo_ps->cfgPrmIntInfo_pas[STDYWHL_CFGPRM_INT_GEAR_RATIO].currValue_f32;
                        trqLimit_f32 = (t_float32)f_mtrInfo_ps->cfg_ps->currentMax_A;
                        if((trqConstant_f32 > 0.0F) && (gearRatio_f32 > 0.0F))
                        {
                            trqLimit_f32 = (t_float32)f_mtrInfo_ps->cfg_ps->currentMax_A * trqConstant_f32 * gearRatio_f32;
                        }

                        if(trqLimit_f32 > 0.0F)
                        {
                            if(cmdValue_f32 > trqLimit_f32)
                            {
                                cmdValue_f32 = trqLimit_f32;
                                Ret_e = RC_WARNING_LIMIT_REACHED;
                            }
                            else if(cmdValue_f32 < (-trqLimit_f32))
                            {
                                cmdValue_f32 = -trqLimit_f32;
                                Ret_e = RC_WARNING_LIMIT_REACHED;
                            }
                        }
                    }
                    cmdID_e = STDYWHL_CMD_CTRL_TRQ_CTRL;
                    conv_u.f32 = cmdValue_f32;
                    cmdValue_u.torqueCtrl_s.torque_u32 = conv_u.u32;
                    cmdValue_u.torqueCtrl_s.duration_u32 = STDYWHL_TRQCTRL_DURATION_MS;
                    isCmdToSend_b = TRUE;
                break;

                case STDYWHL_CTRL_TYPE_NB:
                default:
                    Ret_e = RC_ERROR_WRONG_CONFIG;
                    FMKSRL_LOG("[STDYWHL] : OPE_RUNNING invalid ctrl type mtr=%d type=%d",
                               (t_uint32)f_mtrInfo_ps->selfId_e,
                               (t_uint32)setpoint_ps->ctrlType_e);
                    ASSERT((t_uint16)setpoint_ps->ctrlType_e);
                break;
            }

            if((isCmdToSend_b == TRUE) && (Ret_e >= RC_OK))
            {
                t_eReturnCode sendRet_e;

                sendRet_e = s_STDYWHL_SendCmd(f_mtrInfo_ps->selfId_e, cmdID_e, &cmdValue_u);
                if(sendRet_e < RC_OK)
                {
                    Ret_e = sendRet_e;
                    FMKSRL_LOG("[STDYWHL] : OPE_RUNNING send cmd failed mtr=%d cmd=%d ret=%d",
                               (t_uint32)f_mtrInfo_ps->selfId_e,
                               (t_uint32)cmdID_e,
                               (t_uint32)sendRet_e);
                }
                else
                {
                    setpoint_ps->isReq_b = FALSE;
                }
            }
        }

        if(Ret_e >= RC_OK)
        {
            if((f_mtrInfo_ps->cfg_ps->enableSoftLimits_b == TRUE)
            && (f_mtrInfo_ps->cfg_ps->posMin_rad <= f_mtrInfo_ps->cfg_ps->posMax_rad))
            {
                if((feedback_ps->position_rad < f_mtrInfo_ps->cfg_ps->posMin_rad)
                || (feedback_ps->position_rad > f_mtrInfo_ps->cfg_ps->posMax_rad))
                {
                    f_mtrInfo_ps->aswInfo.faultID_e = STDYWHL_FAULTID_POSITION_ERROR;
                    FMKSRL_LOG("[STDYWHL] : OPE_RUNNING pos out of range mtr=%d pos=%f min=%f max=%f",
                               (t_uint32)f_mtrInfo_ps->selfId_e,
                               feedback_ps->position_rad,
                               f_mtrInfo_ps->cfg_ps->posMin_rad,
                               f_mtrInfo_ps->cfg_ps->posMax_rad);
                    if(f_mtrInfo_ps->errorCb_pcb != (t_cbSTDYWHL_ErrorCallback *)NULL_FUNCTION)
                    {
                        f_mtrInfo_ps->errorCb_pcb(f_mtrInfo_ps->selfId_e, f_mtrInfo_ps->aswInfo.faultID_e);
                    }
                    Ret_e = RC_WARNING_LIMIT_REACHED;
                }
            }

            limitMax_f32 = (t_float32)f_mtrInfo_ps->cfg_ps->velMax_rpm;
            speedLimitRads_f32 = limitMax_f32 * rpmToRads_f32;
            if(speedLimitRads_f32 > 0.0F)
            {
                absValue_f32 = feedback_ps->velocity_rads;
                if(absValue_f32 < 0.0F)
                {
                    absValue_f32 = -absValue_f32;
                }
                if(absValue_f32 > speedLimitRads_f32)
                {
                    f_mtrInfo_ps->aswInfo.faultID_e = STDYWHL_FAULTID_FREQ_TOO_HIGH;
                    FMKSRL_LOG("[STDYWHL] : OPE_RUNNING speed out of range mtr=%d speed=%f lim=%f",
                               (t_uint32)f_mtrInfo_ps->selfId_e,
                               feedback_ps->velocity_rads,
                               speedLimitRads_f32);
                    if(f_mtrInfo_ps->errorCb_pcb != (t_cbSTDYWHL_ErrorCallback *)NULL_FUNCTION)
                    {
                        f_mtrInfo_ps->errorCb_pcb(f_mtrInfo_ps->selfId_e, f_mtrInfo_ps->aswInfo.faultID_e);
                    }
                    Ret_e = RC_WARNING_LIMIT_REACHED;
                }
            }

            if(f_mtrInfo_ps->cfg_ps->enableTorqueLimit_b == TRUE)
            {
                trqConstant_f32 = f_mtrInfo_ps->cfgPrmFloatInfo_pas[STDYWHL_CFGPRM_FLOAT_TORQUE_CONSTANT_NM_A].currValue_f32;
                gearRatio_f32 = f_mtrInfo_ps->cfgPrmIntInfo_pas[STDYWHL_CFGPRM_INT_GEAR_RATIO].currValue_f32;
                trqLimit_f32 = (t_float32)f_mtrInfo_ps->cfg_ps->currentMax_A;
                if((trqConstant_f32 > 0.0F) && (gearRatio_f32 > 0.0F))
                {
                    trqLimit_f32 = (t_float32)f_mtrInfo_ps->cfg_ps->currentMax_A * trqConstant_f32 * gearRatio_f32;
                }

                if(trqLimit_f32 > 0.0F)
                {
                    absValue_f32 = feedback_ps->torque_nm;
                    if(absValue_f32 < 0.0F)
                    {
                        absValue_f32 = -absValue_f32;
                    }
                    if(absValue_f32 > trqLimit_f32)
                    {
                        f_mtrInfo_ps->aswInfo.faultID_e = STDYWHL_FAULTID_OVERCURRENT;
                        FMKSRL_LOG("[STDYWHL] : OPE_RUNNING torque out of range mtr=%d torque=%f lim=%f",
                                   (t_uint32)f_mtrInfo_ps->selfId_e,
                                   feedback_ps->torque_nm,
                                   trqLimit_f32);
                        if(f_mtrInfo_ps->errorCb_pcb != (t_cbSTDYWHL_ErrorCallback *)NULL_FUNCTION)
                        {
                            f_mtrInfo_ps->errorCb_pcb(f_mtrInfo_ps->selfId_e, f_mtrInfo_ps->aswInfo.faultID_e);
                        }
                        Ret_e = RC_WARNING_LIMIT_REACHED;
                    }
                }
            }
        }

        if(Ret_e == RC_OK)
        {
            Ret_e = RC_WARNING_PENDING;
        }
    }

    return Ret_e;
}
/*********************************
 * s_STDYWHL_FsmMtr_Ope_Calibration
 *********************************/
static t_eReturnCode s_STDYWHL_FsmMtr_Ope_Calibration(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps)
{
    t_eReturnCode Ret_e;
    t_uSTDYWHL_CmdValue cmdValue_u;
    t_sSTDYWHL_CmdTimeStamp * cmdInfo_ps;

    if(f_mtrInfo_ps == NULL)
    {
        Ret_e = RC_ERROR_PTR_NULL;
        ASSERT((t_uint16)0);
    }
    else 
    {
        cmdInfo_ps = &f_mtrInfo_ps->CmdRcvInfo_pas[STDYWHL_CMD_PRM_STS_CALIBRATION];
        switch(f_mtrInfo_ps->fsmCalibSts_e)
        {
            case STDYWHL_FSM_CALIB_SEND_PHASE_ORDER:
                cmdValue_u.setCalib_s.calibType_u8 = STDYWHL_CALIBTYPE_PHASE;
                Ret_e = s_STDYWHL_SendCmd(  f_mtrInfo_ps->selfId_e,
                                            STDYWHL_CMD_PRM_STS_CALIBRATION,
                                            &cmdValue_u);
                if(Ret_e == RC_OK)
                {
                    Ret_e = RC_WARNING_PENDING;
                    f_mtrInfo_ps->fsmCalibSts_e = STDYWHL_FSM_CALIB_WAIT_PHASE_ORDER;
                }
            break;
            case STDYWHL_FSM_CALIB_WAIT_PHASE_ORDER:
                if(cmdInfo_ps->isRcv_b == TRUE)
                {
                    if(f_mtrInfo_ps->aswInfo.mtrRet_e == STDYWHL_RETCODE_OK)
                    {
                        f_mtrInfo_ps->fsmCalibSts_e = STDYWHL_FSM_CALIB_SEND_ENCODER;
                    }
                }
                Ret_e = RC_WARNING_PENDING;
            break;
            case STDYWHL_FSM_CALIB_SEND_ENCODER:
                cmdValue_u.setCalib_s.calibType_u8 = STDYWHL_CALIBTYPE_ECDR;
                Ret_e = s_STDYWHL_SendCmd(  f_mtrInfo_ps->selfId_e,
                                            STDYWHL_CMD_PRM_STS_CALIBRATION,
                                            &cmdValue_u);
                if(Ret_e == RC_OK)
                {
                    Ret_e = RC_WARNING_PENDING;
                    f_mtrInfo_ps->fsmCalibSts_e = STDYWHL_FSM_CALIB_WAIT_ENCODER;
                }
            break;
            case STDYWHL_FSM_CALIB_WAIT_ENCODER:
                if(cmdInfo_ps->isRcv_b == TRUE)
                {
                    if(f_mtrInfo_ps->aswInfo.mtrRet_e == STDYWHL_RETCODE_OK)
                    {
                        Ret_e = RC_OK;
                        f_mtrInfo_ps->fsmCalibSts_e = STDYWHL_FSM_CALIB_SEND_PHASE_ORDER;
                    }
                    else 
                    {
                        Ret_e = RC_ERROR_FAULT_DETECTED;
                        f_mtrInfo_ps->aswInfo.faultID_e = STDYWHL_FAULTID_CALIBRATION_ERROR;
                    }
                }
                else 
                {
                    Ret_e = RC_WARNING_PENDING;
                }
            break;
            default:
                ASSERT((t_uint16)f_mtrInfo_ps->fsmCalibSts_e);
                f_mtrInfo_ps->fsmCalibSts_e = STDYWHL_FSM_CALIB_SEND_PHASE_ORDER;
        }
    }

    return Ret_e;
}

/*********************************
 * s_STDYWHL_FsmMtr_Ope_PostRun
 *********************************/
static t_eReturnCode s_STDYWHL_FsmMtr_Ope_PostRun(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps)
{
    t_eReturnCode Ret_e;

    if(f_mtrInfo_ps == NULL)
    {
        Ret_e = RC_ERROR_PTR_NULL;
        ASSERT((t_uint16)0);
    }
    else 
    {
        Ret_e = s_STDYWHL_SendCmd(  f_mtrInfo_ps->selfId_e,
                                    STDYWHL_CMD_CTRL_STOP_MTR,
                                    NULL);
        if(Ret_e == RC_OK)
        {
            f_mtrInfo_ps->fsmOpeSts_e = STDYWHL_FSM_OPE_WAIT_START_ACK;
        }
        else 
        {
            ASSERT((t_uint16)Ret_e);
        }
    }

    return Ret_e;
}

/*********************************
 * s_STDYWHL_FsmMtr_Ope_WaitStopAck
 *********************************/
static t_eReturnCode s_STDYWHL_FsmMtr_Ope_WaitStopAck(t_sSTDYWHL_MotorInfo * f_mtrInfo_ps)
{
    t_eReturnCode Ret_e;
    t_uint32 currentTime_u32;
    t_sSTDYWHL_CmdTimeStamp * cmdInfo_ps;
    
    if(f_mtrInfo_ps == NULL)
    {
        Ret_e = RC_ERROR_PTR_NULL;
        ASSERT((t_uint16)0);
    }
    else 
    {
        //---- wait ctrl sts off & mtretcode ok & rcv stop motor ----//
        FMKCPU_GetTick(&currentTime_u32);
        cmdInfo_ps = &f_mtrInfo_ps->CmdRcvInfo_pas[STDYWHL_CMD_CTRL_STOP_MTR];

        if((currentTime_u32 - cmdInfo_ps->timeWait_u32) > STDYWHL_RX_TIMEOUT_MS)
        {
            if(f_mtrInfo_ps->errorCb_pcb != (t_cbSTDYWHL_ErrorCallback *)NULL_FUNCTION)
            {
                f_mtrInfo_ps->errorCb_pcb(f_mtrInfo_ps->selfId_e, STDYWHL_FAULTID_ABSENCE);
            }
            f_mtrInfo_ps->aswInfo.faultID_e = STDYWHL_FAULTID_ABSENCE;
            Ret_e = RC_WARNING_LIMIT_REACHED;
        }
        else if(cmdInfo_ps->isRcv_b == TRUE)
        {
            if(f_mtrInfo_ps->aswInfo.mtrRet_e == STDYWHL_RETCODE_OK)
            {
                Ret_e = RC_OK;
            }
            else 
            {
                Ret_e = RC_ERROR_WRONG_RESULT;
                ASSERT((t_uint16)0);
            }
        }
    }
    return Ret_e;
}


/*********************************
 * s_STDYWHL_SendCmd
 *********************************/
static t_eReturnCode s_STDYWHL_SendCmd( t_eSTDYWHL_MotorId f_MtrID_e,
                                        t_eSTDYWHL_FrameCmd f_CmdID_e, 
                                        t_uSTDYWHL_CmdValue * f_cmdValue_pu)
{
    t_eReturnCode Ret_e;
    t_sFMKFDCAN_TxItem canItem_s;
    t_sSTDYWHL_CmdTimeStamp * mtrFrameInfo_ps;
    t_uint8 payload_ua8[(t_uint32)STDYWHL_CAN_PAYLOAD_LEN];

    if((f_CmdID_e >= STDYWHL_CMD_NB)
    || (f_MtrID_e >= STDYWHL_MOTOR_ID_NB))
    {
        Ret_e = RC_ERROR_PARAM_INVALID;
        ASSERT((t_uint16)f_CmdID_e);
    }
    else 
    {
        Ret_e = RC_OK;
        mtrFrameInfo_ps = &g_MotorInfo_as[f_MtrID_e].CmdRcvInfo_pas[f_CmdID_e];
        //---- construct payload ----//
        canItem_s.BitRate_e = FMKFDCAN_BITRATE_SWITCH_OFF;
        canItem_s.frameFormat_e = FMKFDCAN_FRAME_FORMAT_CLASSIC;
        canItem_s.ItemId_s.FramePurpose_e = FMKFDCAN_FRAME_PURPOSE_DATA; 
        canItem_s.ItemId_s.IdType_e = FMKFDCAN_IDTYPE_STANDARD;
        canItem_s.CanMsg_s.Direction_e = FMKFDCAN_NODE_DIRECTION_TX;
        canItem_s.CanMsg_s.Dlc_e = STDYWHL_CAN_PAYLOAD_LEN;
        canItem_s.ItemId_s.Identifier_u32 = c_STDYWHL_CanId_au32[f_MtrID_e];

        //---- byte 0 is cmd type -----//
        (void)SafeMem_memclear(payload_ua8, (t_uint16)STDYWHL_CAN_PAYLOAD_LEN);
        payload_ua8[0] = c_STDYWHYL_FrameCmdID_au8[f_CmdID_e];
        // ---- set payload depending on msg ---- //
        switch(f_CmdID_e)
        {
            case STDYWHL_CMD_CFG_RST_CFG:
            case STDYWHL_CMD_CFG_REFRESH_CFG:
            case STDYWHL_CMD_CTRL_START_MTR:
            case STDYWHL_CMD_CTRL_STOP_MTR:
            case STDYWHL_CMD_CTRL_STOP_CTRL:
            case STDYWHL_CMD_PRM_STS_GET_VERSION:
            case STDYWHL_CMD_PRM_STS_GET_FAULT:
            case STDYWHL_CMD_PRM_STS_ACK_FAULT:
                //---- no payload needed ----//
            break;
            case STDYWHL_CMD_CFG_MODIFY_CFG:
                payload_ua8[1] = f_cmdValue_pu->modifyCfg_s.cfgType_u8;
                payload_ua8[2] = f_cmdValue_pu->modifyCfg_s.cfgID_u8;
                payload_ua8[4] = Mu8ExtractByte0fromU32(f_cmdValue_pu->modifyCfg_s.value_u32);
                payload_ua8[5] = Mu8ExtractByte1fromU32(f_cmdValue_pu->modifyCfg_s.value_u32);
                payload_ua8[6] = Mu8ExtractByte2fromU32(f_cmdValue_pu->modifyCfg_s.value_u32);
                payload_ua8[7] = Mu8ExtractByte3fromU32(f_cmdValue_pu->modifyCfg_s.value_u32);
            break;
            case STDYWHL_CMD_PRM_MODIFY_PRM:
                payload_ua8[1] = f_cmdValue_pu->modifyPrm_s.prmID_u8;
                payload_ua8[4] = Mu8ExtractByte0fromU32(f_cmdValue_pu->modifyPrm_s.value_u32);
                payload_ua8[5] = Mu8ExtractByte1fromU32(f_cmdValue_pu->modifyPrm_s.value_u32);
                payload_ua8[6] = Mu8ExtractByte2fromU32(f_cmdValue_pu->modifyPrm_s.value_u32);
                payload_ua8[7] = Mu8ExtractByte3fromU32(f_cmdValue_pu->modifyPrm_s.value_u32);
            break;
            case STDYWHL_CMD_CFG_RETRIEVE_CFG:
                payload_ua8[1] = f_cmdValue_pu->retrieveCfg_s.cfgType_u8;
                payload_ua8[2] = f_cmdValue_pu->retrieveCfg_s.cfgID_u8;
            break;
            case STDYWHL_CMD_CTRL_TRQ_CTRL:
                payload_ua8[1] = Mu8ExtractByte0fromU32(f_cmdValue_pu->torqueCtrl_s.torque_u32);
                payload_ua8[2] = Mu8ExtractByte1fromU32(f_cmdValue_pu->torqueCtrl_s.torque_u32);
                payload_ua8[3] = Mu8ExtractByte2fromU32(f_cmdValue_pu->torqueCtrl_s.torque_u32);
                payload_ua8[4] = Mu8ExtractByte3fromU32(f_cmdValue_pu->torqueCtrl_s.torque_u32);
                payload_ua8[5] = (t_uint8)(f_cmdValue_pu->torqueCtrl_s.duration_u32);
                payload_ua8[6] = (t_uint8)(f_cmdValue_pu->torqueCtrl_s.duration_u32 >> 8);
                payload_ua8[7] = (t_uint8)(f_cmdValue_pu->torqueCtrl_s.duration_u32 >> 16);
            break;
            case STDYWHL_CMD_CTRL_SPEED_CTRL:
                payload_ua8[1] = Mu8ExtractByte0fromU32(f_cmdValue_pu->speedCtrl_s.speed_u32);
                payload_ua8[2] = Mu8ExtractByte1fromU32(f_cmdValue_pu->speedCtrl_s.speed_u32);
                payload_ua8[3] = Mu8ExtractByte2fromU32(f_cmdValue_pu->speedCtrl_s.speed_u32);
                payload_ua8[4] = Mu8ExtractByte3fromU32(f_cmdValue_pu->speedCtrl_s.speed_u32);
                payload_ua8[5] = (t_uint8)(f_cmdValue_pu->speedCtrl_s.duration_u32);
                payload_ua8[6] = (t_uint8)(f_cmdValue_pu->speedCtrl_s.duration_u32 >> 8);
                payload_ua8[7] = (t_uint8)(f_cmdValue_pu->speedCtrl_s.duration_u32 >> 16);
            break;
            case STDYWHL_CMD_CTRL_POS_CTRL:
                payload_ua8[1] = Mu8ExtractByte0fromU32(f_cmdValue_pu->positionCtrl_s.position_u32);
                payload_ua8[2] = Mu8ExtractByte1fromU32(f_cmdValue_pu->positionCtrl_s.position_u32);
                payload_ua8[3] = Mu8ExtractByte2fromU32(f_cmdValue_pu->positionCtrl_s.position_u32);
                payload_ua8[4] = Mu8ExtractByte3fromU32(f_cmdValue_pu->positionCtrl_s.position_u32);
                payload_ua8[5] = (t_uint8)(f_cmdValue_pu->positionCtrl_s.duration_u32);
                payload_ua8[6] = (t_uint8)(f_cmdValue_pu->positionCtrl_s.duration_u32 >> 8);
                payload_ua8[7] = (t_uint8)(f_cmdValue_pu->positionCtrl_s.duration_u32 >> 16);
            break;
            case STDYWHL_CMD_PRM_RETRIEVE_PRM:
                payload_ua8[1] = f_cmdValue_pu->retrievePrm_s.prmID_u8;
            break;
            case STDYWHL_CMD_PRM_STS_RETRIEVE_INDICATOR:
                payload_ua8[1] = f_cmdValue_pu->retrieveIndicator_s.indicatorID_u8;
            break;
            case STDYWHL_CMD_PRM_STS_CALIBRATION:
                payload_ua8[1] = f_cmdValue_pu->setCalib_s.calibType_u8;
            break;
            case STDYWHL_CMD_PRM_UPDATE_FIRMWARE:
            case STDYWHL_CMD_CTRL_PTS_CTRL:
                ASSERT((t_uint16)f_CmdID_e);
                Ret_e = RC_ERROR_NOT_ALLOWED;
            break;
            case STDYWHL_CMD_NB:
            default:
                Ret_e = RC_ERROR_PARAM_INVALID;
                break;
        }
        if(Ret_e == RC_OK)
        {
            canItem_s.CanMsg_s.data_pu8 = payload_ua8;
            Ret_e = FMKFDCAN_SendTxItem(    STDYWHL_CAN_NODE_ID,
                                            canItem_s);
            if(Ret_e == RC_OK)
            {
                mtrFrameInfo_ps->isRcv_b = FALSE;
                FMKCPU_GetTick(&mtrFrameInfo_ps->timeWait_u32);
            }
        }
    }

    return Ret_e;
}

/*********************************
 * s_STDYWHL_RequestInterpreter
 *********************************/
static t_eReturnCode s_STDYWHL_RequestInterpreter(t_sSTDYWHL_msgPayload f_msgPayload_s)
{
    t_eReturnCode Ret_e;
    t_eSTDYWHL_RetCode mtrRetcode_e;
    t_eSTDYWHL_MotorId mtrID_e;
    t_sSTDYWHL_MotorInfo * mtrInfo_ps;
    t_uint8 idxMtr_u8;

    Ret_e = RC_WARNING_NO_OPERATION;

    for(idxMtr_u8 = (t_uint8)0; idxMtr_u8 < STDYWHL_MOTOR_ID_NB ; idxMtr_u8++)
    {
        if(f_msgPayload_s.msgId_u32 == c_STDYWHL_CanId_au32[idxMtr_u8])
        {
            Ret_e = RC_OK;
            mtrID_e = (t_eSTDYWHL_MotorId)idxMtr_u8;
            break;
        }
    }
    if(Ret_e != RC_OK)
    {
        ASSERT((t_uint16)f_msgPayload_s.msgId_u32);
    }
    else 
    {
        mtrInfo_ps = &g_MotorInfo_as[mtrID_e];

        switch(f_msgPayload_s.data_ua8[0])
        {
            case STDYWHL_CMDID_PRM_STS_GET_FAULT:
            mtrRetcode_e = f_msgPayload_s.data_ua8[1];
            if(mtrRetcode_e == STDYWHL_RETCODE_OK)
            {
                mtrInfo_ps->aswInfo.faultID_e = (t_eSTDYWHL_FaultId)f_msgPayload_s.data_ua8[2];
            }
            else 
            {
                FMKSRL_LOG("[STDYWHL] : STS_GET_FAULT, wrong result Mtr retcode -> %d", mtrRetcode_e);
            }
            
            mtrInfo_ps->aswInfo.mtrRet_e = mtrRetcode_e;
            break;
            case STDYWHL_CMDID_PRM_STS_ACK_FAULT:
                mtrRetcode_e = f_msgPayload_s.data_ua8[1];
                if(mtrRetcode_e == STDYWHL_RETCODE_OK)
                {
                    mtrInfo_ps->ackSts_e = STDYWHL_ACK_STS_RCV_ACK_OK;
                }
                else 
                {
                    ASSERT((t_uint16)mtrRetcode_e);
                    mtrInfo_ps->ackSts_e = STDYWHL_ACK_STS_RCV_ACK_ERROR;
                    FMKSRL_LOG("[STDYWHL] : ACK_FAULT, wrong result Mtr retcode -> %d", mtrRetcode_e);
                }
            break;
            case STDYWHL_CMDID_CTRL_START_MTR:
                mtrRetcode_e = f_msgPayload_s.data_ua8[1];
                mtrInfo_ps->aswInfo.mtrRet_e = mtrRetcode_e;
                if(mtrRetcode_e != STDYWHL_RETCODE_OK)
                {
                    ASSERT((t_uint16)mtrRetcode_e);
                    FMKSRL_LOG("[STDYWHL] : START_MTR, wrong result Mtr retcode -> %d", mtrRetcode_e);
                }
            case STDYWHL_CMDID_CTRL_STOP_MTR:
                mtrRetcode_e = f_msgPayload_s.data_ua8[1];
                mtrInfo_ps->aswInfo.mtrRet_e = mtrRetcode_e;
                if(mtrRetcode_e != STDYWHL_RETCODE_OK)
                {
                    ASSERT((t_uint16)mtrRetcode_e);
                    FMKSRL_LOG("[STDYWHL] : STOP_MTR, wrong result Mtr retcode -> %d", mtrRetcode_e);
                }
            break;
            break;
            case STDYWHL_CMDID_CTRL_STOP_CTRL:
                mtrRetcode_e = f_msgPayload_s.data_ua8[1];
                mtrInfo_ps->aswInfo.mtrRet_e = mtrRetcode_e;
                if(mtrRetcode_e == STDYWHL_RETCODE_OK)
                {
                    mtrInfo_ps->setPointInfo_s.ctrlSts_e = STDYWHL_CTRL_STS_OFF;
                }
                else 
                {
                    ASSERT((t_uint16)mtrRetcode_e);
                    FMKSRL_LOG("[STDYWHL] : STOP_CTRL, wrong result Mtr retcode -> %d", mtrRetcode_e);
                }
            break;
            case STDYWHL_CMDID_CFG_MODIFY_CFG:
                Ret_e = s_STDYWHL_UpdatePrm(STDYWHL_CMD_CFG_MODIFY_CFG, 
                                            mtrInfo_ps, 
                                            f_msgPayload_s);
            break;
            case STDYWHL_CMDID_CFG_RETRIEVE_CFG:
                Ret_e = s_STDYWHL_UpdatePrm(STDYWHL_CMD_CFG_RETRIEVE_CFG, 
                                            mtrInfo_ps, 
                                            f_msgPayload_s);
            break;
            case STDYWHL_CMDID_PRM_MODIFY_PRM:
                Ret_e = s_STDYWHL_UpdatePrm(STDYWHL_CMD_PRM_MODIFY_PRM, 
                                            mtrInfo_ps, 
                                            f_msgPayload_s);
            break;
            
            case STDYWHL_CMDID_PRM_RETRIEVE_PRM:
                Ret_e = s_STDYWHL_UpdatePrm(STDYWHL_CMD_PRM_RETRIEVE_PRM, 
                                            mtrInfo_ps, 
                                            f_msgPayload_s);
            break;
            case STDYWHL_CMDID_CFG_RST_CFG:
                Ret_e = s_STDYWHL_UpdatePrm(STDYWHL_CMD_CFG_RST_CFG, 
                                            mtrInfo_ps, 
                                            f_msgPayload_s);
            break;
            case STDYWHL_CMDID_CFG_REFRESH_CFG:
                Ret_e = s_STDYWHL_UpdatePrm(STDYWHL_CMD_CFG_REFRESH_CFG, 
                                            mtrInfo_ps, 
                                            f_msgPayload_s);
            break;
            case STDYWHL_CMDID_CTRL_TRQ_CTRL:
            case STDYWHL_CMDID_CTRL_SPEED_CTRL:
            case STDYWHL_CMDID_CTRL_POS_CTRL:
            {
                t_float32 trq_gear_ratio_f32;
                t_uint16 trqInteger_u16;
                t_uint16 spdInteger_u16;

                mtrRetcode_e = f_msgPayload_s.data_ua8[1];
                if(mtrRetcode_e == STDYWHL_RETCODE_OK)
                {
                    //---- update control feedback ----//
                    mtrInfo_ps->feedbackInfo_s.temperature_f32 = 
                        f_msgPayload_s.data_ua8[2];
                    mtrInfo_ps->feedbackInfo_s.position_rad = (t_float32)(
                        (t_uint32)Mu16BuildFromByte(f_msgPayload_s.data_ua8[3], f_msgPayload_s.data_ua8[4])
                        * STDYWHL_GAIN_FEEDBACK_POSITION 
                        + STDYWHL_OFFSET_FEEDBACK_POSITION
                    );

                    spdInteger_u16 = ((t_uint16)f_msgPayload_s.data_ua8[5] << 4
                        | (t_uint16)f_msgPayload_s.data_ua8[6] >> 4);

                    mtrInfo_ps->feedbackInfo_s.velocity_rads = (t_float32)(
                        spdInteger_u16
                        * STDYWHL_GAIN_FEEDBACK_SPEED
                        + STDYWHL_OFFSET_FEEDBACK_SPEED
                    );

                    trq_gear_ratio_f32 = 
                        mtrInfo_ps->cfgPrmFloatInfo_pas[STDYWHL_CFGPRM_FLOAT_TORQUE_CONSTANT_NM_A].currValue_f32
                        * (t_float32)mtrInfo_ps->cfgPrmIntInfo_pas[STDYWHL_CFGPRM_INT_GEAR_RATIO].currValue_f32;

                    trqInteger_u16 = ((t_uint16)((f_msgPayload_s.data_ua8[6] & 0x000FU) << 8)
                        | (t_uint16)f_msgPayload_s.data_ua8[7]);

                    mtrInfo_ps->feedbackInfo_s.torque_nm = (t_float32)(
                        trqInteger_u16
                        * STDYWHL_GAIN_FEEDBACK_TORQUE * trq_gear_ratio_f32
                        + STDYWHL_OFFSET_FEEDBACK_TORQUE * trq_gear_ratio_f32
                    );
                }
                else 
                {
                    FMKSRL_LOG("[STDYWHL] : CTRL, wrong result Mtr retcode -> %d", mtrRetcode_e);
                }

                mtrInfo_ps->aswInfo.mtrRet_e = mtrRetcode_e;
            }
            break;
            case STDYWHL_CMDID_PRM_STS_CALIBRATION:
                mtrRetcode_e = f_msgPayload_s.data_ua8[1];
                mtrInfo_ps->aswInfo.mtrRet_e = mtrRetcode_e;
                if(mtrRetcode_e != STDYWHL_RETCODE_OK)
                {
                    FMKSRL_LOG("[STDYWHL] : CALIB, wrong result Mtr retcode -> %d", mtrRetcode_e);
                }
            break;
            case STDYWHL_CMDID_PRM_UPDATE_FIRMWARE:
            case STDYWHL_CMDID_CTRL_PTS_CTRL:
            case STDYWHL_CMDID_PRM_STS_RETRIEVE_INDICATOR:
            case STDYWHL_CMDID_PRM_STS_GET_VERSION:
                //---- no action, don't care for now ----//
                Ret_e = RC_OK;
            break;
            default:
                break;
        }
        if(Ret_e == RC_OK)
        {
            Ret_e = s_STDYWHL_UpdateTimeStampsRcv(f_msgPayload_s.msgId_u32, mtrInfo_ps);

            if(Ret_e == RC_WARNING_NO_OPERATION)
            {
                ASSERT((t_uint16)f_msgPayload_s.msgId_u32);
            }
        }
    }

    return Ret_e;
}

/*********************************
 * s_STDYWHL_FindPrmIndex
 *********************************/
static t_eReturnCode s_STDYWHL_FindPrmIndex(t_eSTDYWHL_PrmType f_prmType_e,
                                            t_uint8 f_cfgId_u8,
                                            t_uint8 *f_SoprmID_pu8)
{
    t_eReturnCode Ret_e;
    t_uint8 idxCfg_u8;
    t_uint8 idxPrm_u8;

    if(f_SoprmID_pu8 == (t_uint8 *)NULL)
    {
        Ret_e = RC_ERROR_PTR_NULL;
        ASSERT((t_uint16)0);
    }
    else if(f_prmType_e >= STDYWHL_PRM_TYPE_NB)
    {
        Ret_e = RC_ERROR_PARAM_INVALID;
        ASSERT((t_uint16)0);
    }
    else 
    {
        Ret_e = RC_WARNING_NO_OPERATION;

        switch(f_prmType_e)
        {
            case STDYWHL_PRM_TYPE_INTEGER:
                for(idxCfg_u8 = (t_uint8)0U; idxCfg_u8 < (t_uint8)STDYWHL_CFGPRM_INT_NB; idxCfg_u8++)
                {
                    if(c_STDYWHYL_CfgPrmIntID_au8[idxCfg_u8] == f_cfgId_u8)
                    {
                        *f_SoprmID_pu8 = idxCfg_u8;
                        Ret_e = RC_OK;
                    }
                }
                if(Ret_e == RC_WARNING_NO_OPERATION)
                {
                    ASSERT((t_uint16)f_cfgId_u8);
                }
            break;
            case STDYWHL_PRM_TYPE_FLOAT:
                for(idxCfg_u8 = (t_uint8)0U; idxCfg_u8 < (t_uint8)STDYWHL_CFGPRM_FLOAT_NB; idxCfg_u8++)
                {
                    if(c_STDYWHYL_CfgPrmFloatID_au8[idxCfg_u8] == f_cfgId_u8)
                    {
                        *f_SoprmID_pu8 = idxCfg_u8;
                        Ret_e = RC_OK;
                    }
                }
                if(Ret_e == RC_WARNING_NO_OPERATION)
                {
                    ASSERT((t_uint16)f_cfgId_u8);
                }
            break;
            case STDYWHL_PRM_TYPE_RUNTIME:
                for(idxPrm_u8 = (t_uint8)0U; idxPrm_u8 < (t_uint8)STDYWHL_RUNTIME_PRM_NB; idxPrm_u8++)
                {
                    if(c_STDYWHL_RuntimePrmID_au8[idxPrm_u8] == f_cfgId_u8)
                    {
                        *f_SoprmID_pu8 = idxPrm_u8;
                        Ret_e = RC_OK;
                    }
                }
                if(Ret_e == RC_WARNING_NO_OPERATION)
                {
                    ASSERT((t_uint16)f_cfgId_u8);
                }
            break;
        }
    }

    return Ret_e;
}

/*********************************
 * s_STDYWHL_UpdateCfgPrmFromModifyAck
 *********************************/
static t_eReturnCode s_STDYWHL_UpdatePrm(   t_eSTDYWHL_FrameCmd f_frameID_e,
                                            t_sSTDYWHL_MotorInfo *f_mtrInfo_ps,
                                            t_sSTDYWHL_msgPayload f_msgPayload_s)
{
    t_eReturnCode Ret_e;
   t_eSTDYWHL_PrmType soPrmType_e;
    t_uint8 drvPrmID_u8;
    t_uint8 soPrmID_u8;
    t_eSTDYWHL_RetCode mtrRetcode_e;
    t_uint32 prmValue_u32;
    t_float32 prmValue_f32;

    if(f_mtrInfo_ps == (t_sSTDYWHL_MotorInfo *)NULL)
    {
        Ret_e = RC_ERROR_PTR_NULL;
    }
    else 
    {
        Ret_e = RC_OK;
        //--- there id three type of parameter : integer, float, runtime (not epprom saved)
        //          first, we have to identify based on f_frameID_e the type of parameter
        //          then find the prm Id idx depending on it 
        //          then apply change depending on f_frameID -----//

        //---- get information ----//
        if((f_frameID_e == STDYWHL_CMD_CFG_RETRIEVE_CFG)
        || (f_frameID_e == STDYWHL_CMD_CFG_MODIFY_CFG)
        || (f_frameID_e == STDYWHL_CMD_CFG_RST_CFG)
        || (f_frameID_e == STDYWHL_CMD_CFG_REFRESH_CFG))
        {
            soPrmType_e = (t_eSTDYWHL_PrmType)f_msgPayload_s.data_ua8[1];
            drvPrmID_u8 = f_msgPayload_s.data_ua8[2];
            mtrRetcode_e = f_msgPayload_s.data_ua8[3];
        }
        else if((f_frameID_e == STDYWHL_CMD_PRM_RETRIEVE_PRM)
        ||      (f_frameID_e == STDYWHL_CMD_PRM_MODIFY_PRM))
        {
            drvPrmID_u8 = f_msgPayload_s.data_ua8[1];
            mtrRetcode_e = f_msgPayload_s.data_ua8[2];
            soPrmType_e = STDYWHL_PRM_TYPE_RUNTIME;
        }
        else 
        {
            ASSERT((t_uint16)f_frameID_e);
            Ret_e = RC_ERROR_PARAM_INVALID;
        }

        //---- update prm idx ----//
        if((f_frameID_e == STDYWHL_CMD_CFG_RETRIEVE_CFG)
        || (f_frameID_e == STDYWHL_CMD_PRM_RETRIEVE_PRM))
        { 
            if(mtrRetcode_e == STDYWHL_RETCODE_OK)
            {
                Ret_e = s_STDYWHL_FindPrmIndex( soPrmType_e,
                                                drvPrmID_u8,
                                                &soPrmID_u8);
                if(Ret_e == RC_OK)
                {
                    prmValue_u32 = Mu32BuildFromByte(   f_msgPayload_s.data_ua8[4],
                                                        f_msgPayload_s.data_ua8[5],
                                                        f_msgPayload_s.data_ua8[6],
                                                        f_msgPayload_s.data_ua8[7]);
                    if(soPrmType_e == STDYWHL_PRM_TYPE_FLOAT)
                    {
                        if(f_mtrInfo_ps->cfgPrmFloatInfo_pas[soPrmID_u8].state_e == STDYWHL_SOPRM_STATE_WAIT_GET_ACK)
                        {
                            (void)SafeMem_memcpy(&prmValue_f32, &prmValue_u32, sizeof(prmValue_f32));
                            f_mtrInfo_ps->cfgPrmFloatInfo_pas[soPrmID_u8].currValue_f32 = prmValue_f32;
                            f_mtrInfo_ps->cfgPrmFloatInfo_pas[soPrmID_u8].state_e = STDYWHL_SOPRM_STATE_APPLIED;
                        }
                        else 
                        {
                            //---- unexpected ID ----//
                            ASSERT((t_uint16)soPrmID_u8);
                        }
                        
                    }
                    else 
                    {
                        if(f_mtrInfo_ps->cfgPrmIntInfo_pas[soPrmID_u8].state_e == STDYWHL_SOPRM_STATE_WAIT_GET_ACK)
                        {
                            prmValue_f32 = (t_uint32)prmValue_u32;
                            f_mtrInfo_ps->cfgPrmIntInfo_pas[soPrmID_u8].currValue_f32 = prmValue_f32;
                            f_mtrInfo_ps->cfgPrmIntInfo_pas[soPrmID_u8].state_e = STDYWHL_SOPRM_STATE_APPLIED;
                        }
                        else 
                        {
                            //---- unexpected ID ----//
                            ASSERT((t_uint16)soPrmID_u8);
                        }
                    }                    
                }
            }
            else 
            {
                ASSERT((t_uint16)mtrRetcode_e);
                f_mtrInfo_ps->cfgPrmIntInfo_pas[soPrmID_u8].state_e = STDYWHL_SOPRM_STATE_ERROR;
                f_mtrInfo_ps->cfgPrmIntInfo_pas[soPrmID_u8].currValue_f32 = 0.0F;
            }
        }
        else if((f_frameID_e == STDYWHL_CMD_CFG_MODIFY_CFG)
             || (f_frameID_e == STDYWHL_CMD_PRM_MODIFY_PRM))
        {
            if(mtrRetcode_e == STDYWHL_RETCODE_OK)
            {
                if(soPrmType_e == STDYWHL_PRM_TYPE_FLOAT)
                {
                    if(f_mtrInfo_ps->cfgPrmFloatInfo_pas[soPrmID_u8].state_e == STDYWHL_SOPRM_STATE_WAIT_APPLY_ACK)
                    {
                        f_mtrInfo_ps->cfgPrmFloatInfo_pas[soPrmID_u8].state_e = STDYWHL_SOPRM_STATE_APPLIED;
                    }
                    else 
                    {
                        //---- unexpected ID ----//
                        ASSERT((t_uint16)soPrmID_u8);
                    }
                }
                else 
                {
                    if(f_mtrInfo_ps->cfgPrmIntInfo_pas[soPrmID_u8].state_e == STDYWHL_SOPRM_STATE_WAIT_APPLY_ACK)
                    {
                        f_mtrInfo_ps->cfgPrmIntInfo_pas[soPrmID_u8].state_e = STDYWHL_SOPRM_STATE_APPLIED;
                    }
                    else 
                    {
                        //---- unexpected ID ----//
                        ASSERT((t_uint16)soPrmID_u8);
                    }
                }
            }
            else 
            {
                ASSERT((t_uint16)mtrRetcode_e);
                f_mtrInfo_ps->cfgPrmIntInfo_pas[soPrmID_u8].state_e = STDYWHL_SOPRM_STATE_ERROR;
                f_mtrInfo_ps->cfgPrmIntInfo_pas[soPrmID_u8].currValue_f32 = 0.0F;
            }   
        }
        else if(f_frameID_e == STDYWHL_CMD_CFG_RST_CFG)
        {
            if(mtrRetcode_e == STDYWHL_RETCODE_OK)
            {
                if(f_mtrInfo_ps->cfgPrmFloatInfo_pas[soPrmID_u8].state_e == STDYWHL_SOPRM_STATE_WAIT_RESET_ACK)
                {
                    f_mtrInfo_ps->cfgPrmFloatInfo_pas[soPrmID_u8].state_e = STDYWHL_SOPRM_STATE_APPLIED;
                }
                else 
                {
                    //---- unexpected ID ----//
                    ASSERT((t_uint16)soPrmID_u8);
                }
            }
            else 
            {
                ASSERT((t_uint16)mtrRetcode_e);
                f_mtrInfo_ps->cfgPrmIntInfo_pas[soPrmID_u8].state_e = STDYWHL_SOPRM_STATE_ERROR;
                f_mtrInfo_ps->cfgPrmIntInfo_pas[soPrmID_u8].currValue_f32 = 0.0F;
            }  
        }
        else if(f_frameID_e == STDYWHL_CMD_CFG_REFRESH_CFG)
        {
            if(mtrRetcode_e == STDYWHL_RETCODE_OK)
            {
                if(f_mtrInfo_ps->cfgPrmFloatInfo_pas[soPrmID_u8].state_e == STDYWHL_SOPRM_STATE_WAIT_REFRESH_ACK)
                {
                    f_mtrInfo_ps->cfgPrmFloatInfo_pas[soPrmID_u8].state_e = STDYWHL_SOPRM_STATE_APPLIED;
                }
                else 
                {
                    //---- unexpected ID ----//
                    ASSERT((t_uint16)soPrmID_u8);
                }
            }
            else 
            {
                ASSERT((t_uint16)mtrRetcode_e);
                f_mtrInfo_ps->cfgPrmIntInfo_pas[soPrmID_u8].state_e = STDYWHL_SOPRM_STATE_ERROR;
                f_mtrInfo_ps->cfgPrmIntInfo_pas[soPrmID_u8].currValue_f32 = 0.0F;
            }  
        }
        else 
        {
            ASSERT((t_uint16)f_frameID_e);
            Ret_e = RC_ERROR_PARAM_INVALID;
        }
        if(Ret_e == RC_OK)
        {
            f_mtrInfo_ps->aswInfo.mtrRet_e = mtrRetcode_e;
        }
    }

    return Ret_e;
}

/*********************************
 * s_STDYWHL_SendCfgPrm
 *********************************/
static t_eReturnCode s_STDYWHL_SendCfgPrm(  t_eSTDYWHL_MotorId f_MtrID_e,
                                            t_eSTDYWHL_CfgPrmIntId f_prmID_e,
                                            t_uint32 f_prmValue_u32)
{
    t_eReturnCode Ret_e;
    t_uSTDYWHL_CmdValue cmdValue_u;
    t_sSTDYWHL_CfgPrmInfo * intPrmInfo_pas;

    if((f_MtrID_e >= STDYWHL_MOTOR_ID_NB)
    || (f_prmID_e >= STDYWHL_CFGPRM_INT_NB))
    {
        Ret_e = RC_ERROR_PARAM_INVALID;
        ASSERT((t_uint16)f_MtrID_e);
    }
    else 
    {
        intPrmInfo_pas = g_MotorInfo_as[f_MtrID_e].cfgPrmIntInfo_pas;

        cmdValue_u.modifyCfg_s.cfgID_u8 = 
            c_STDYWHYL_CfgPrmIntID_au8[f_prmID_e];
        cmdValue_u.modifyCfg_s.cfgType_u8 = STDYWHL_CFGTYPE_INTEGER;
        cmdValue_u.modifyCfg_s.value_u32 = f_prmValue_u32;

        Ret_e = s_STDYWHL_SendCmd(  f_MtrID_e,
                                    STDYWHL_CMD_CFG_MODIFY_CFG,
                                    &cmdValue_u);
        if(Ret_e == RC_OK)
        {
            intPrmInfo_pas[f_prmID_e].currValue_f32 =
                (t_float32)f_prmValue_u32;
            intPrmInfo_pas[f_prmID_e].state_e = STDYWHL_SOPRM_STATE_WAIT_APPLY_ACK;
        }
    }

    return Ret_e;
}

/*********************************
 * s_STDYWHL_UpdateTimeStampsRcv
 *********************************/
static t_eReturnCode s_STDYWHL_UpdateTimeStampsRcv( t_uint32 f_msgID_u32, 
                                                    t_sSTDYWHL_MotorInfo * f_mtrInfo_ps)
{   
    t_eReturnCode Ret_e;

    if(f_mtrInfo_ps == NULL)
    {
        Ret_e = RC_ERROR_PTR_NULL;
        ASSERT((t_uint16)0);
    }
    else 
    {
        Ret_e = RC_WARNING_NO_OPERATION;
        t_eSTDYWHL_FrameCmd soFrameID_e;

        for(t_uint8 idxSoPrm_u8 = (t_uint8)0 ; 
        (idxSoPrm_u8 < STDYWHL_CMD_NB) 
        && (Ret_e = RC_WARNING_NO_OPERATION) ; 
        idxSoPrm_u8++)
        {
            if(c_STDYWHYL_FrameCmdID_au8[idxSoPrm_u8] == (t_uint8)f_msgID_u32)
            {
                soFrameID_e = (t_eSTDYWHL_FrameCmd)idxSoPrm_u8;
                Ret_e = RC_OK;
            }
        }
        if(Ret_e == RC_OK)
        {
            FMKCPU_GetTick(&g_lastCmdRcvTime_u32);
            f_mtrInfo_ps->CmdRcvInfo_pas[soFrameID_e].isRcv_b = TRUE;
        }
    }

    return Ret_e;
}

/*********************************
 * s_STDYWHL_CanRcvCallback
 *********************************/
static void s_STDYWHL_CanRcvCallback(t_eFMKFDCAN_NodeList f_Node_e,
                                    t_sFMKFDCAN_RxItemEvent f_RxItem_s, 
                                    t_eFMKFDCAN_NodeStatus f_NodeStatus_e)
{
    t_eReturnCode Ret_e;
    t_sSTDYWHL_msgPayload msgPayload_s;

    if(f_Node_e != STDYWHL_CAN_NODE_ID)
    {
        ASSERT((t_uint16)f_Node_e);
    }
    else if(f_RxItem_s.CanMsg_s.Dlc_e != STDYWHL_CAN_PAYLOAD_LEN)
    {
        ASSERT((t_uint16)(f_RxItem_s.ItemId_s.Identifier_u32));
    }
    else if(f_NodeStatus_e != FMKFDCAN_NODE_STATE_OK)
    {
        ASSERT((t_uint16)f_NodeStatus_e);
    }
    else 
    {
        msgPayload_s.msgId_u32 = (t_uint32)f_RxItem_s.ItemId_s.Identifier_u32;
        Ret_e = SafeMem_memcpy( &msgPayload_s.data_ua8, 
                                f_RxItem_s.CanMsg_s.data_pu8,
                                (t_uint16)STDYWHL_CAN_PAYLOAD_LEN);
        if(Ret_e != RC_OK)
        {
            ASSERT((t_uint16)Ret_e);
        }
        else 
        {
            Ret_e = LIBQUEUE_WriteElement(  &g_RxSoftQueueMngmt_s,
                                            &msgPayload_s,
                                            sizeof(t_sSTDYWHL_msgPayload));
            if(Ret_e != RC_OK)
            {
                ASSERT((t_uint16)Ret_e);
            }
        }
    }

    return;
}
//************************************************************************************
// End of File
//************************************************************************************

/**
 *
 *	@brief
 *	@note   
 *
 *
 *	@param[in] 
 *	@param[out]
 *	 
 *
 *
 */



