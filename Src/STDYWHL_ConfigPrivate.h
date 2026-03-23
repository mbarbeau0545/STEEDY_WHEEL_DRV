/**
 * @file        CL42T_ConfigPrivate.h
 * @brief       Driver Module for Driver CL42T.
 * @note        TemplateDetailsDescription.\n
 *
 * @author      mba
 * @date        21/01/2025
 * @version     1.0
 */
  
#ifndef STDYWHL_CONFIGPRIVATE_H_INCLUDED
#define STDYWHL_CONFIGPRIVATE_H_INCLUDED

    // ********************************************************************
    // *                      Includes
    // ********************************************************************
    #include "./STDYWHL_ConfigPublic.h"
    #include "FMK_HAL/FMK_CAN/Src/FMK_FDCAN.h"
    // ********************************************************************
    // *                      Defines
    // ********************************************************************
    ///@brief Define CAN Node use 
    #define STDYWHL_CAN_NODE_ID                             (FMKFDCAN_NODE_2)
    #define STDYWHL_CAN_PAYLOAD_LEN                         (FMKFDCAN_DLC_8)
    ///@brief Information for can id serial
    #define STDYWHL_CAN_ID_COMMON                            ((t_uint32)0x600)
    #define STDYWHL_CAN_ID_MASK                              ((t_uint32)0x600)

    ///@brief rx buffer size
    #define STDYWHL_RX_BUFFER_SIZE                          ((t_uint32)80)
    #define STDYWHL_RX_ELEMENT_SIZE                         ((t_uint16)(sizeof(t_uint8) * FMKFDCAN_DLC_8))

    ///@brief Reception msg timeout 
    #define STDYWHL_RX_TIMEOUT_MS                           ((t_uint32)500) 

    ///@brief define max duration control 
    #define STDYWHL_SPDCTRL_DURATION_MS                     ((t_uint32)0xFFFFFF) // 5000)
    #define STDYWHL_POSCTRL_DURATION_MS                     ((t_uint32)0xFFFFFF) // 1000)
    #define STDYWHL_TRQCTRL_DURATION_MS                     ((t_uint32)0xFFFFFF) // 5000)
    
    ///@brief number of msg treated per cycle
    #define STDYWHL_MSG_TREAT_ELEM_MAX                      ((t_uint8)30)
    ///@brief GAIN--OFFSET for feeedback position and speed
    #define STDYWHL_GAIN_FEEDBACK_POSITION                  ((t_float32)25.0F / 65535.0F)
    #define STDYWHL_OFFSET_FEEDBACK_POSITION                ((t_float32)-12.5F)
    #define STDYWHL_GAIN_FEEDBACK_SPEED                     ((t_float32)130.0F / 4095.0F)
    #define STDYWHL_OFFSET_FEEDBACK_SPEED                   ((t_float32)-65.0F)
    #define STDYWHL_GAIN_FEEDBACK_TORQUE                    ((t_float32)450.0F / 4095.0F)
    #define STDYWHL_OFFSET_FEEDBACK_TORQUE                  ((t_float32)-225.0F)

    ///@brief Frame Specification Id 
    #define STDYWHL_CMDID_CFG_RST_CFG                     ((t_uint8)0x81)
    #define STDYWHL_CMDID_CFG_REFRESH_CFG                 ((t_uint8)0x82)
    #define STDYWHL_CMDID_CFG_MODIFY_CFG                  ((t_uint8)0x83)
    #define STDYWHL_CMDID_CFG_RETRIEVE_CFG                ((t_uint8)0x84)
    #define STDYWHL_CMDID_CTRL_START_MTR                  ((t_uint8)0x91)
    #define STDYWHL_CMDID_CTRL_STOP_MTR                   ((t_uint8)0x92)
    #define STDYWHL_CMDID_CTRL_TRQ_CTRL                   ((t_uint8)0x93)
    #define STDYWHL_CMDID_CTRL_SPEED_CTRL                 ((t_uint8)0x94)
    #define STDYWHL_CMDID_CTRL_POS_CTRL                   ((t_uint8)0x95)
    #define STDYWHL_CMDID_CTRL_PTS_CTRL                   ((t_uint8)0x96)
    #define STDYWHL_CMDID_CTRL_STOP_CTRL                  ((t_uint8)0x97)
    #define STDYWHL_CMDID_PRM_MODIFY_PRM                  ((t_uint8)0xA1)
    #define STDYWHL_CMDID_PRM_RETRIEVE_PRM                ((t_uint8)0xA2)
    #define STDYWHL_CMDID_PRM_STS_GET_VERSION             ((t_uint8)0xB1)
    #define STDYWHL_CMDID_PRM_STS_GET_FAULT               ((t_uint8)0xB2)
    #define STDYWHL_CMDID_PRM_STS_ACK_FAULT               ((t_uint8)0xB3)
    #define STDYWHL_CMDID_PRM_STS_RETRIEVE_INDICATOR      ((t_uint8)0xB4)
    #define STDYWHL_CMDID_PRM_STS_CALIBRATION      ((t_uint8)0xB5)
    #define STDYWHL_CMDID_PRM_UPDATE_FIRMWARE             ((t_uint8)0xC1)

    ///@brief Config Parameter Int Id
    #define STDYWHL_CFGPRM_INTID_POLE_PAIRS                       ((t_uint8)0x00)
    #define STDYWHL_CFGPRM_INTID_RATED_CURRENT_A                  ((t_uint8)0x01)
    #define STDYWHL_CFGPRM_INTID_MAX_SPEED_RPM                    ((t_uint8)0x02)
    #define STDYWHL_CFGPRM_INTID_RATED_VOLTAGE_V                  ((t_uint8)0x06)
    #define STDYWHL_CFGPRM_INTID_PWM_FREQUENCY_HZ                 ((t_uint8)0x07)
    #define STDYWHL_CFGPRM_INTID_DEFAULT_KP_CURRENT_LOOP          ((t_uint8)0x08)
    #define STDYWHL_CFGPRM_INTID_DEFAULT_KI_CURRENT_LOOP          ((t_uint8)0x09)
    #define STDYWHL_CFGPRM_INTID_DEFAULT_KP_SPEED_LOOP            ((t_uint8)0x0C)
    #define STDYWHL_CFGPRM_INTID_DEFAULT_KI_SPEED_LOOP            ((t_uint8)0x0D)
    #define STDYWHL_CFGPRM_INTID_DEFAULT_KP_POSITION_LOOP         ((t_uint8)0x0E)
    #define STDYWHL_CFGPRM_INTID_DEFAULT_KI_POSITION_LOOP         ((t_uint8)0x0F)
    #define STDYWHL_CFGPRM_INTID_DEFAULT_KD_POSITION_LOOP         ((t_uint8)0x10)
    #define STDYWHL_CFGPRM_INTID_GEAR_RATIO                       ((t_uint8)0x11)
    #define STDYWHL_CFGPRM_INTID_CAN_ID                           ((t_uint8)0x12)
    #define STDYWHL_CFGPRM_INTID_HOST_MASTER_CAN_ID               ((t_uint8)0x13)
    #define STDYWHL_CFGPRM_INTID_ZERO_POSITION_OUTPUT_SHAFT       ((t_uint8)0x14)
    #define STDYWHL_CFGPRM_INTID_POWER_OFF_POSITION_OUTPUT_SHAFT  ((t_uint8)0x15)
    #define STDYWHL_CFGPRM_INTID_OVER_VOLTAGE_THRESHOLD_V         ((t_uint8)0x16)
    #define STDYWHL_CFGPRM_INTID_UNDER_VOLTAGE_THRESHOLD_V        ((t_uint8)0x17)
    #define STDYWHL_CFGPRM_INTID_CAN_BAUD_RATE                    ((t_uint8)0x18)
    #define STDYWHL_CFGPRM_INTID_DEFAULT_KP_FLUX_WEAKENING        ((t_uint8)0x19)
    #define STDYWHL_CFGPRM_INTID_DEFAULT_KI_FLUX_WEAKENING        ((t_uint8)0x1A)
    #define STDYWHL_CFGPRM_INTID_OVER_TEMPERATURE_THRESHOLD       ((t_uint8)0x20)
    #define STDYWHL_CFGPRM_INTID_PROTOCOL_OVER_CAN                ((t_uint8)0x1C)

    ///@brief Config Parameter Float Id
    #define STDYWHL_CFGPRM_FLOATID_RS_OHM                         ((t_uint8)0x00)
    #define STDYWHL_CFGPRM_FLOATID_LS_H                           ((t_uint8)0x01)
    #define STDYWHL_CFGPRM_FLOATID_BACK_EMF_CONSTANT_VRMS_KRPM    ((t_uint8)0x02)
    #define STDYWHL_CFGPRM_FLOATID_TORQUE_CONSTANT_NM_A           ((t_uint8)0x03)
    #define STDYWHL_CFGPRM_FLOATID_SAMPLING_RESISTOR_OHM          ((t_uint8)0x04)
    #define STDYWHL_CFGPRM_FLOATID_AMPLIFICATION_GAIN             ((t_uint8)0x05)

    ///@brief runtime parameter ID
    #define STDYWHL_RUNTIME_PRMID_KP_CURRENT_LOOP          ((t_uint8)0x08)
    #define STDYWHL_RUNTIME_PRMID_KI_CURRENT_LOOP          ((t_uint8)0x09)
    #define STDYWHL_RUNTIME_PRMID_KP_SPEED_LOOP            ((t_uint8)0x0C)
    #define STDYWHL_RUNTIME_PRMID_KI_SPEED_LOOP            ((t_uint8)0x0D)
    #define STDYWHL_RUNTIME_PRMID_KP_POSITION_LOOP         ((t_uint8)0x0E)
    #define STDYWHL_RUNTIME_PRMID_KI_POSITION_LOOP         ((t_uint8)0x0F)
    #define STDYWHL_RUNTIME_PRMID_KD_POSITION_LOOP         ((t_uint8)0x10)

    ///@brief CAN ID motor 
    #define STDYWHL_CAN_ID_MOTOR_1                                ((t_uint32)0x610)
    #define STDYWHL_CAN_ID_MOTOR_2                                ((t_uint32)0x611)
    #define STDYWHL_CAN_ID_MOTOR_3                                ((t_uint32)0x612)
    #define STDYWHL_CAN_ID_MOTOR_4                                ((t_uint32)0x613)
    // ********************************************************************
    // *                      Types
    // ********************************************************************

    //-----------------------------ENUM TYPES-----------------------------//
 
    /* CAUTION : Automatic generated code section for Enum: Start */

    /* CAUTION : Automatic generated code section for Enum: End */

    ///@brief Retcode stdywheel
    typedef enum 
    {
        STDYWHL_RETCODE_OK = 0x00,                      //---- sucess ----//
        STDYWHL_RETCODE_ERROR_FAILURE = 0x01,           //---- failed ----//
        STDYWHL_RETCODE_ERROR_UNKNOWN_CMD = 0x02,       //---- Unknown Command ----//
        STDYWHL_RETCODE_ERROR_UNKNOWN_ID = 0x03,        //---- Unknown ID ----//
        STDYWHL_RETCODE_ERROR_RO_REGISTER = 0x04,       //---- Read-Only Register ----//
        STDYWHL_RETCODE_ERROR_UNKNOWN_REGISTER = 0x05,  //---- Unknown Register ----//
        STDYWHL_RETCODE_ERROR_STRING_FORMAT = 0x06,     //---- String Format Error ----//
        STDYWHL_RETCODE_ERROR_DATA_FORMAT = 0x07,       //---- Data Format Error ----//
        STDYWHL_RETCODE_ERROR_WO_REGISTER = 0x0B,       //---- Write-Only Register ----//

        STDYWHL_RETCODE_WAITING = 0xFF
    } t_eSTDYWHL_RetCode;

    /// @brief Command Id For Frame command
    typedef enum 
    {
        STDYWHL_CMD_CFG_RST_CFG = 0,            // ---- Reset Configuration ----//
        STDYWHL_CMD_CFG_REFRESH_CFG,            // ---- Refresh Configuration ----//
        STDYWHL_CMD_CFG_MODIFY_CFG,             // ---- Modify Configuration ----//
        STDYWHL_CMD_CFG_RETRIEVE_CFG,           // ---- Retrieve Configuration ----//
        STDYWHL_CMD_CTRL_START_MTR,             // ---- Start Motor ----//
        STDYWHL_CMD_CTRL_STOP_MTR,              // ---- Stop Motor ----//
        STDYWHL_CMD_CTRL_TRQ_CTRL,              // ---- Torque Control ----//
        STDYWHL_CMD_CTRL_SPEED_CTRL,            // ---- Speed Control ----//
        STDYWHL_CMD_CTRL_POS_CTRL,              // ---- Position Control ----//
        STDYWHL_CMD_CTRL_PTS_CTRL,              // ---- Position/Torque/Speed Control ----//
        STDYWHL_CMD_CTRL_STOP_CTRL,             // ---- Stop Control ----//
        STDYWHL_CMD_PRM_MODIFY_PRM,             // ---- Modify Parameter ----//
        STDYWHL_CMD_PRM_RETRIEVE_PRM,           // ---- Retrieve Parameter ----//
        STDYWHL_CMD_PRM_STS_GET_VERSION,        // ---- Get Version ----//
        STDYWHL_CMD_PRM_STS_GET_FAULT,          // ---- Get Fault ----//
        STDYWHL_CMD_PRM_STS_ACK_FAULT,          // ---- Get Acknowledged Fault ----//
        STDYWHL_CMD_PRM_STS_RETRIEVE_INDICATOR, // ---- Retrieve Indicator ----//
        STDYWHL_CMD_PRM_STS_CALIBRATION,        // ---- Make calibration ----//
        STDYWHL_CMD_PRM_UPDATE_FIRMWARE,        // ---- Update Firmware ----//

        STDYWHL_CMD_NB
    } t_eSTDYWHL_FrameCmd;

    ///@brief type of parameter 
    typedef enum 
    {
        STDYWHL_PRM_TYPE_INTEGER = 0,
        STDYWHL_PRM_TYPE_FLOAT,
        STDYWHL_PRM_TYPE_RUNTIME,

        STDYWHL_PRM_TYPE_NB
    } t_eSTDYWHL_PrmType;
    ///@brief Configuration Id for Int parameters
    typedef enum
    {
        STDYWHL_CFGPRM_INT_POLE_PAIRS = 0,                      // 0x00
        STDYWHL_CFGPRM_INT_RATED_CURRENT_A,                     // 0x01
        STDYWHL_CFGPRM_INT_MAX_SPEED_RPM,                       // 0x02
        STDYWHL_CFGPRM_INT_RATED_VOLTAGE_V,                     // 0x06
        STDYWHL_CFGPRM_INT_PWM_FREQUENCY_HZ,                    // 0x07
        STDYWHL_CFGPRM_INT_DEFAULT_KP_CURRENT_LOOP,             // 0x08
        STDYWHL_CFGPRM_INT_DEFAULT_KI_CURRENT_LOOP,             // 0x09
        STDYWHL_CFGPRM_INT_DEFAULT_KP_SPEED_LOOP,               // 0x0C
        STDYWHL_CFGPRM_INT_DEFAULT_KI_SPEED_LOOP,               // 0x0D
        STDYWHL_CFGPRM_INT_DEFAULT_KP_POSITION_LOOP,            // 0x0E
        STDYWHL_CFGPRM_INT_DEFAULT_KI_POSITION_LOOP,            // 0x0F
        STDYWHL_CFGPRM_INT_DEFAULT_KD_POSITION_LOOP,            // 0x10
        STDYWHL_CFGPRM_INT_GEAR_RATIO,                          // 0x11
        STDYWHL_CFGPRM_INT_CAN_ID,                              // 0x12
        STDYWHL_CFGPRM_INT_HOST_MASTER_CAN_ID,                  // 0x13
        STDYWHL_CFGPRM_INT_ZERO_POSITION_OUTPUT_SHAFT,          // 0x14
        STDYWHL_CFGPRM_INT_POWER_OFF_POSITION_OUTPUT_SHAFT,     // 0x15 (R)
        STDYWHL_CFGPRM_INT_OVER_VOLTAGE_THRESHOLD_V,            // 0x16
        STDYWHL_CFGPRM_INT_UNDER_VOLTAGE_THRESHOLD_V,           // 0x17
        STDYWHL_CFGPRM_INT_CAN_BAUD_RATE,                       // 0x18
        STDYWHL_CFGPRM_INT_DEFAULT_KP_FLUX_WEAKENING,           // 0x19
        STDYWHL_CFGPRM_INT_DEFAULT_KI_FLUX_WEAKENING,           // 0x1A
        STDYWHL_CFGPRM_INT_OVER_TEMPERATURE_THRESHOLD,          // 0x20
        STDYWHL_CFGPRM_INT_PROTOCOL_OVER_CAN,                   // 0x1C (0: GIM, 1: MIT)

        STDYWHL_CFGPRM_INT_NB
    } t_eSTDYWHL_CfgPrmIntId;

    ///@brief Configuration Id for Float parameters (32-bit signed float)
    typedef enum
    {
        STDYWHL_CFGPRM_FLOAT_RS_OHM = 0,                        // 0x00
        STDYWHL_CFGPRM_FLOAT_LS_H,                              // 0x01
        STDYWHL_CFGPRM_FLOAT_BACK_EMF_CONSTANT_VRMS_KRPM,       // 0x02
        STDYWHL_CFGPRM_FLOAT_TORQUE_CONSTANT_NM_A,              // 0x03
        STDYWHL_CFGPRM_FLOAT_SAMPLING_RESISTOR_OHM,             // 0x04
        STDYWHL_CFGPRM_FLOAT_AMPLIFICATION_GAIN,                // 0x05

        STDYWHL_CFGPRM_FLOAT_NB
    } t_eSTDYWHL_CfgPrmFloatId;

    ///@brief enum for runtime param (not register in EEPROM)
    typedef enum 
    {
        STDYWHL_RUNTIME_PRM_KP_CURRENT_LOOP = 0,
        STDYWHL_RUNTIME_PRM_KI_CURRENT_LOOP,
        STDYWHL_RUNTIME_PRM_KP_SPEED_LOOP,
        STDYWHL_RUNTIME_PRM_KI_SPEED_LOOP,
        STDYWHL_RUNTIME_PRM_KP_POSITION_LOOP,
        STDYWHL_RUNTIME_PRM_KI_POSITION_LOOP,
        STDYWHL_RUNTIME_PRM_KD_POSITION_LOOP,

        STDYWHL_RUNTIME_PRM_NB
    } t_eSTDYWHL_RuntimePrm;

    ///@brief union set get command 
    typedef union
    {
        struct { 
            t_uint8 cfgType_u8;
            t_uint8 cfgID_u8;
            t_uint32 value_u32;
        } modifyCfg_s;
        struct { 
            t_uint8 cfgType_u8;
            t_uint8 cfgID_u8;
        } retrieveCfg_s;
        struct { 
            t_uint32 torque_u32;
            t_uint32 duration_u32;
        } torqueCtrl_s;
        struct {
            t_uint32 speed_u32;
            t_uint32 duration_u32;
        } speedCtrl_s;
        struct { t_uint32 position_u32;
            t_uint32 duration_u32;
        } positionCtrl_s;
        struct {
            t_uint8 prmID_u8;
            t_uint32 value_u32;
        } modifyPrm_s;
        struct {
            t_uint8 prmID_u8;
        } retrievePrm_s;
        struct {
            t_uint8 indicatorID_u8;
        } retrieveIndicator_s;
        struct {
            t_uint8 calibType_u8;
        } setCalib_s;
    } t_uSTDYWHL_CmdValue;
    //-----------------------------STRUCT TYPES---------------------------//

    /* CAUTION : Automatic generated code section for Structure: Start */

    /* CAUTION : Automatic generated code section for Structure: End */

    // ********************************************************************
    // *                      Prototypes
    // ********************************************************************
        
    // ********************************************************************
    // *                      Variables
    // ********************************************************************
    /// @brief Mapping for frame ID
    const t_uint8 c_STDYWHYL_FrameCmdID_au8[STDYWHL_CMD_NB] = {
        STDYWHL_CMDID_CFG_RST_CFG,
        STDYWHL_CMDID_CFG_REFRESH_CFG,
        STDYWHL_CMDID_CFG_MODIFY_CFG,
        STDYWHL_CMDID_CFG_RETRIEVE_CFG,
        STDYWHL_CMDID_CTRL_START_MTR,
        STDYWHL_CMDID_CTRL_STOP_MTR,
        STDYWHL_CMDID_CTRL_TRQ_CTRL,
        STDYWHL_CMDID_CTRL_SPEED_CTRL,
        STDYWHL_CMDID_CTRL_POS_CTRL,
        STDYWHL_CMDID_CTRL_PTS_CTRL,
        STDYWHL_CMDID_CTRL_STOP_CTRL,
        STDYWHL_CMDID_PRM_MODIFY_PRM,
        STDYWHL_CMDID_PRM_RETRIEVE_PRM,
        STDYWHL_CMDID_PRM_STS_GET_VERSION,
        STDYWHL_CMDID_PRM_STS_GET_FAULT,
        STDYWHL_CMDID_PRM_STS_ACK_FAULT,
        STDYWHL_CMDID_PRM_STS_RETRIEVE_INDICATOR,
        STDYWHL_CMDID_PRM_STS_CALIBRATION,
        STDYWHL_CMDID_PRM_UPDATE_FIRMWARE
    };

    /// @brief Mapping for cfg integer prm ID
    const t_uint8 c_STDYWHYL_CfgPrmIntID_au8[STDYWHL_CFGPRM_INT_NB] = {
        STDYWHL_CFGPRM_INTID_POLE_PAIRS,
        STDYWHL_CFGPRM_INTID_RATED_CURRENT_A,
        STDYWHL_CFGPRM_INTID_MAX_SPEED_RPM,
        STDYWHL_CFGPRM_INTID_RATED_VOLTAGE_V,
        STDYWHL_CFGPRM_INTID_PWM_FREQUENCY_HZ,
        STDYWHL_CFGPRM_INTID_DEFAULT_KP_CURRENT_LOOP,
        STDYWHL_CFGPRM_INTID_DEFAULT_KI_CURRENT_LOOP,
        STDYWHL_CFGPRM_INTID_DEFAULT_KP_SPEED_LOOP,
        STDYWHL_CFGPRM_INTID_DEFAULT_KI_SPEED_LOOP,
        STDYWHL_CFGPRM_INTID_DEFAULT_KP_POSITION_LOOP,
        STDYWHL_CFGPRM_INTID_DEFAULT_KI_POSITION_LOOP,
        STDYWHL_CFGPRM_INTID_DEFAULT_KD_POSITION_LOOP,
        STDYWHL_CFGPRM_INTID_GEAR_RATIO,
        STDYWHL_CFGPRM_INTID_CAN_ID,
        STDYWHL_CFGPRM_INTID_HOST_MASTER_CAN_ID,
        STDYWHL_CFGPRM_INTID_ZERO_POSITION_OUTPUT_SHAFT,
        STDYWHL_CFGPRM_INTID_POWER_OFF_POSITION_OUTPUT_SHAFT,
        STDYWHL_CFGPRM_INTID_OVER_VOLTAGE_THRESHOLD_V,
        STDYWHL_CFGPRM_INTID_UNDER_VOLTAGE_THRESHOLD_V,
        STDYWHL_CFGPRM_INTID_CAN_BAUD_RATE,
        STDYWHL_CFGPRM_INTID_DEFAULT_KP_FLUX_WEAKENING,
        STDYWHL_CFGPRM_INTID_DEFAULT_KI_FLUX_WEAKENING,
        STDYWHL_CFGPRM_INTID_OVER_TEMPERATURE_THRESHOLD,
        STDYWHL_CFGPRM_INTID_PROTOCOL_OVER_CAN
    };

    /// @brief Mapping for cfg float prm ID
    const t_uint8 c_STDYWHYL_CfgPrmFloatID_au8[STDYWHL_CFGPRM_FLOAT_NB] = {
        STDYWHL_CFGPRM_FLOATID_RS_OHM,
        STDYWHL_CFGPRM_FLOATID_LS_H,
        STDYWHL_CFGPRM_FLOATID_BACK_EMF_CONSTANT_VRMS_KRPM,
        STDYWHL_CFGPRM_FLOATID_TORQUE_CONSTANT_NM_A,
        STDYWHL_CFGPRM_FLOATID_SAMPLING_RESISTOR_OHM,
        STDYWHL_CFGPRM_FLOATID_AMPLIFICATION_GAIN
    };

    /// @brief Mapping for can motor id standard
    const t_uint32 c_STDYWHL_CanId_au32[STDYWHL_MOTOR_ID_NB] = {
        STDYWHL_CAN_ID_MOTOR_1,
        STDYWHL_CAN_ID_MOTOR_2,
        STDYWHL_CAN_ID_MOTOR_3,
        STDYWHL_CAN_ID_MOTOR_4
    };

    /// @brief Mapping for runtime prm ID
    const t_uint8 c_STDYWHL_RuntimePrmID_au8[STDYWHL_RUNTIME_PRM_NB] = {
        STDYWHL_RUNTIME_PRMID_KP_CURRENT_LOOP,
        STDYWHL_RUNTIME_PRMID_KI_CURRENT_LOOP,
        STDYWHL_RUNTIME_PRMID_KP_SPEED_LOOP,
        STDYWHL_RUNTIME_PRMID_KI_SPEED_LOOP,
        STDYWHL_RUNTIME_PRMID_KP_POSITION_LOOP,
        STDYWHL_RUNTIME_PRMID_KI_POSITION_LOOP,
        STDYWHL_RUNTIME_PRMID_KD_POSITION_LOOP,
    };
    
    ///@brief mapping between cfgprm and runtime prm 
    const t_eSTDYWHL_CfgPrmIntId c_STDYWHL_MappRuntimCfgPrm_ae[STDYWHL_RUNTIME_PRM_NB] = {
        STDYWHL_CFGPRM_INT_DEFAULT_KP_CURRENT_LOOP,
        STDYWHL_CFGPRM_INT_DEFAULT_KI_CURRENT_LOOP,
        STDYWHL_CFGPRM_INT_DEFAULT_KP_SPEED_LOOP,
        STDYWHL_CFGPRM_INT_DEFAULT_KI_SPEED_LOOP,
        STDYWHL_CFGPRM_INT_DEFAULT_KP_POSITION_LOOP,
        STDYWHL_CFGPRM_INT_DEFAULT_KI_POSITION_LOOP,
        STDYWHL_CFGPRM_INT_DEFAULT_KD_POSITION_LOOP,
    };
    //********************************************************************************
    //                      Public functions - Prototyupes
    //********************************************************************************
    
#endif // STDYWHL_CONFIGPRIVATE_H_INCLUDED
//************************************************************************************
// End of File
//************************************************************************************

/**
 *	@brief
 *	@note   
 *
 *
 *	@param[in] 
 *	@param[in]
 *	 
 *
 *
 */
