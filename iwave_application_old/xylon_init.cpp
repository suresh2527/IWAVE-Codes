/*****************************************************************************
 ** This confidential and proprietary code may be used only as authorized
 ** by licensing agreement from Xylon d.o.o.
 ** In the event of publication, the following notice is applicable:
 **
 ** Copyright 2024 - Xylon d.o.o.
 ** All rights reserved.
 **
 ** The entire notice above must be reproduced on all authorized copies.
 *****************************************************************************/

/**
 *
 * @file main.cpp
 *
 **/


/********************************************************************************
 *                              Include files
 *******************************************************************************/
#include "VecCmdApi.h"
#include "utils.hpp"
#include "user_config.hpp"
#ifdef ENABLE_GSTREAMER
#include <gst/gst.h>
#endif
#include "isp.hpp"
#include "hw_cam.hpp"
#include <chrono>
#include <thread>


/********************************************************************************
 *                                 Definitions
 *******************************************************************************/

#define C_RAW_BUFF_ADDR 0x30000000
#define C_YUV_BUFF_ADDR 0x32000000

 // If user config path is not passed as a cmd line argument, the application will
 // load user config file from binaries default path.
#define BINARIES_DEFAULT_PATH    "/run/media/mmcblk0p1"

#ifdef DEF_IWAVE // test pattern generator

    #define CONF_DEFAULT_FILENAME    "user_config_iwave.json"
    #define C_YUV_WIN_HRES (1764 - 1)
    #define C_YUV_WIN_VRES (1080 - 1)
    #define C_RAW_WIN_HRES (1920 - 1)
    #define C_RAW_WIN_VRES (1080 - 1)

#else // zcu106

    #define CONF_DEFAULT_FILENAME    "user_config_zcu106.json"
    #define C_YUV_WIN_HRES (1920 - 1)
    #define C_YUV_WIN_VRES (1080 - 1)
    #define C_RAW_WIN_HRES (1920 - 1)
    #define C_RAW_WIN_VRES (1080 - 1)
#endif

#ifdef DEF_VIP_IWAVE // test pattern generator on VIP
  #undef CONF_DEFAULT_FILENAME
  #define CONF_DEFAULT_FILENAME    "user_config_vip_iwave_tpg.json"
#endif

#ifdef DEF_IWAVE_CAMS // VIP cameras
  #undef CONF_DEFAULT_FILENAME
  #define CONF_DEFAULT_FILENAME    "user_config_vip_iwave.json"
#endif

#if DEF_PPI_IWAVE_CAMS //VIP PPI cameras
    #undef CONF_DEFAULT_FILENAME
    #define CONF_DEFAULT_FILENAME    "user_config_framebuf_iwave.json"
#endif

#ifdef DEF_USE_APP_FOR_ERR_CHK_TESTS_ONLY
    #define init_hwConfig(f)
#endif


/*******************************************************************************
 *                                 Global variables
 *******************************************************************************/



/*******************************************************************************
 *                                 Functions
 *******************************************************************************/

int xylon_init(int argc, char *argv[])
{

  // Load user config file.
  std::string confFilePath;
  PRINT("MAIN: argv[0] %s \n ", argv[0]);
  if (argc > 1)
  {
    confFilePath = argv[0];
    PRINT("MAIN: Load confFilePath: %s \n ", confFilePath.c_str());
  }
  else
  {
    // Load default config file.
    confFilePath = std::string(BINARIES_DEFAULT_PATH) + "/" + CONF_DEFAULT_FILENAME;
    PRINT("MAIN: No confFilePath provided, using default: %s \n", confFilePath.c_str());
  }
 
  PRINT(" XYLON: Starting application...\n");

  // Initialize UserConfig (must be called once)
  UserConfig::init(confFilePath);

  // Print application parameters.
  UserConfig::getInstance().Print();

  // ===========================================================
  //                  Local definitions
  // ===========================================================

  // ===================== CVC settings =============================
  uint32_t layer0Ctrl = 0x00;
  uint32_t layer1Ctrl = UserConfig::getInstance().USE_8MPIX() ? 0x01 : 0x00;
  uint32_t layer2Ctrl = UserConfig::getInstance().USE_2MPIX() ? 0x01 : 0x00;

#ifdef DEF_IWAVE
  __off64_t cvcBaseAddress = 0xa0000000;
#else // zcu106
  __off64_t cvcBaseAddress = 0xa0010000;
#endif
  std::vector<std::pair<int, int>> cvcRegValues =
  {
    std::make_pair(0x0000, 0x57),
    std::make_pair(0x0008, 0x2b),
    std::make_pair(0x0010, 0x93),
    std::make_pair(0x0018, 0x77f),
    std::make_pair(0x0020, 0x3),
    std::make_pair(0x0028, 0x4),
    std::make_pair(0x0030, 0x23),
    std::make_pair(0x0038, 0x437),
    std::make_pair(0x138, layer0Ctrl),
    std::make_pair(0x0180, C_RAW_BUFF_ADDR), // L1 READ ADDR, RAW
    std::make_pair(0x0190, 0x77f),
    std::make_pair(0x0198, 0x437),
    std::make_pair(0x01A0, 0x77f),
    std::make_pair(0x01A8, 0x437),
    std::make_pair(0x01B8, layer1Ctrl),
    std::make_pair(0x01C0, 0x0),
    std::make_pair(0x0200, C_YUV_BUFF_ADDR), // L2 READ ADDR, YUV
    std::make_pair(0x0210, 0x77f),
    std::make_pair(0x0218, 0x437),
    std::make_pair(0x0220, 0x77f),
    std::make_pair(0x0228, 0x437),
    std::make_pair(0x0238, layer2Ctrl),
    std::make_pair(0x0040, 0x0015),
    std::make_pair(0x0048, 0x0),
  };

  // ============== WIN settings =====================

#ifdef DEF_IWAVE
  // 2Mpix, yuv 422 CVC.
  __off64_t winYuv422BaseAddress = 0xa0090000;
  // 8Mpix, raw 12 CVC.
  __off64_t winRaw12BaseAddress = 0xa0020000;

#else
  // 2Mpix, yuv 422 CVC.
  __off64_t winYuv422BaseAddress = 0xa0030000;
  // 8Mpix, raw 12 CVC.
  __off64_t winRaw12BaseAddress = 0xa0070000;
#endif

  std::vector<std::pair<int, int>> winRaw12RegValues = 
  {
    std::make_pair(0x0000, C_RAW_WIN_HRES),
    std::make_pair(0x0008, C_RAW_WIN_VRES),
    std::make_pair(0x0020, 0x80),       // X SCALE (0x40 = 1, 0x80 = 2 times lower)
    std::make_pair(0x0028, 0x80),       // Y SCALE -||-
    std::make_pair(0x0060, C_RAW_BUFF_ADDR), // WRITE ADDR
    std::make_pair(0x00f0, 0x08000000), // Memory buffer offset
#ifdef DEF_VIP_IWAVE
    // std::make_pair(0x00e8, 0x800),      // STRIDE 2K
    std::make_pair(0x00e8, 0x1000),      // STRIDE 4K
#endif
    std::make_pair(0x0030, 0x101),      // CTRL REG enable
  };

  std::vector<std::pair<int, int>> winYuv422RegValues = 
  {
    std::make_pair(0x0000, C_YUV_WIN_HRES),
    std::make_pair(0x0008, C_YUV_WIN_VRES),
    std::make_pair(0x0060, C_YUV_BUFF_ADDR), // WRITE ADDR
#ifdef DEF_VIP_IWAVE
    // std::make_pair(0x00e8, 0x800),      // STRIDE 2K
    std::make_pair(0x00e8, 0x1000),      // STRIDE 4K
#endif
    std::make_pair(0x0030, 0x101),      // CTRL REG, enable
  };


  // ============= GPIO DESER ====================
  __off64_t gpioDeserAddress = GPIO_DESER_ADDRESS;//0x80020000;

#ifdef DEF_IWAVE

  //! @todo add gpioDeserRegResetValues
  std::vector<std::pair<int, int>> gpioDeserPwdCameraPwd = 
  {
    std::make_pair(0x0000, 0x0), // Enable power down and disable POC for ch1 and ch2
  };
  #ifdef DEF_VIP_IWAVE // TPG/CAMERAS/PPI VIP board
  PRINT("MAIN: setup deserializer PWD \n");
  std::vector<std::pair<int, int>> gpioDeserRegValues = 
  {
        std::make_pair(0x0000, 0x20), // Disable power down.
  };
  #else // TPG FPM board
  PRINT("MAIN: setup deserializer PWD for FPM TPG \n");
  std::vector<std::pair<int, int>> gpioDeserRegValues = 
  {
    std::make_pair(0x0000, 0x10), // Disable power down.
  };
  #endif
#endif

    // =========== ISP instances ================
    logiIspPointerT logiIspInstance[ISP_NUM_INSTANCES];

    // ========== HW configuration files =================
#ifdef DEF_IWAVE
  std::string plfConfBothChannelsPath = UserConfig::getInstance().PLF_CONF_RAW12_YUV422_FILE_PATH();
#endif
  std::string plfConfRaw12Path = UserConfig::getInstance().PLF_CONF_RAW12_8MPIX_FILE_PATH();
  std::string plfConfYuv422Path = UserConfig::getInstance().PLF_CONF_YUV422_2MPIX_FILE_PATH();


  // =======================================================================
  //                           Application
  // =======================================================================

  // ================ init DESER ======================

#ifdef DEF_IWAVE
  PRINT("MAIN: Initialize deserializer \n");
  PRINT("MAIN: enable camera PWD and disable POC \n");
  ut::initRegisters(gpioDeserAddress, gpioDeserPwdCameraPwd);
  PRINT("MAIN: reset deserializer 500ms \n");
  usleep(500000); // 500ms
  PRINT("MAIN: disable camera PWD \n");
  ut::initRegisters(gpioDeserAddress, gpioDeserRegValues);
  PRINT("MAIN: Initialize deserializer end\n");
#endif

  // ================ init CVC ======================
    if (1)
    {
        PRINT("MAIN: Initialize CVC\n");
        ut::initRegisters(cvcBaseAddress, cvcRegValues);
        PRINT("MAIN: Initialize CVC end\n");
    }
    else
    {
        PRINT("MAIN: No initialize CVC\n");
    }

    // ================ init WIN, ISP and sensor ======================

#ifdef DEF_IWAVE
    if (UserConfig::getInstance().USE_2MPIX() && UserConfig::getInstance().USE_8MPIX())
    {

        PRINT("MAIN: Initialize input \n");
        if (! ut::fileExists(plfConfBothChannelsPath))
        {
            ERROR_PRINT("MAIN: File not found: %s \n", plfConfBothChannelsPath.c_str());
            return 1;
        }
        
        // =================== YUV WIN =====================
        if (1)
        {
            PRINT("MAIN: Initialize WIN yuv422\n");
            ut::initRegisters(winYuv422BaseAddress, winYuv422RegValues);
            PRINT("MAIN: Initialize WIN yuv422 end\n");
        }
        else
        {
            PRINT("MAIN: No initialize WIN yuv422\n");
        }

        // ================= RAW WIN ==========================
        if (1)
        {
            PRINT("MAIN: Initialize WIN raw12\n");
            ut::initRegisters(winRaw12BaseAddress, winRaw12RegValues);
            PRINT("MAIN: Initialize WIN raw12 end\n");
        }
        else
        {
            PRINT("MAIN: No initialize WIN raw12\n");
        }
        // ========= logiISP driver initialization ===================
        PRINT("MAIN: Initialize logiISP\n");
        init_logiISP_driver( logiIspInstance );
        PRINT("MAIN: Initialize logiISP end\n");
        
        // ==============  hw sensors ===========================
        if (1)
        {
            PRINT("MAIN: Init deser \n");
            PRINT("MAIN: Load %s ", plfConfBothChannelsPath.c_str());
            init_hwConfig(plfConfBothChannelsPath.c_str());
            PRINT("MAIN: Init deser end\n");
        }
        else
        {
            PRINT("MAIN: No init deser. \n");
        }

        PRINT("MAIN: Initialize input end \n");
    }
    
    // ================== HW configuration yuv422 2Mpix sensor =================
    else if (UserConfig::getInstance().USE_2MPIX())
    {
        if (! ut::fileExists(plfConfYuv422Path))
        {
            ERROR_PRINT("MAIN: File not found: %s \n", plfConfYuv422Path.c_str());
            return 1;
        }

        if (1)
        {
            PRINT("MAIN: Initialize WIN yuv422\n");
            ut::initRegisters(winYuv422BaseAddress, winYuv422RegValues);
            PRINT("MAIN: Initialize WIN yuv422 end\n");
        }
        else
        {
            PRINT("MAIN: No initialize WIN yuv422\n");
        }
        PRINT("MAIN: Initialize yuv422 2Mpix camera\n");
        init_hwConfig(plfConfYuv422Path.c_str());
        PRINT("MAIN: Initialize yuv422 2Mpix camera end\n");
    }
    // if

    // ================== HW configuration raw12 8Mpix sensor =================
    else if (UserConfig::getInstance().USE_8MPIX() )
    {
        if (! ut::fileExists(plfConfRaw12Path))
        {
            ERROR_PRINT("MAIN: File not found: %s \n", plfConfRaw12Path.c_str());
            return 1;
        }
        if (1)
        {
            PRINT("MAIN: Initialize WIN raw12\n");
            ut::initRegisters(winRaw12BaseAddress, winRaw12RegValues);
            PRINT("MAIN: Initialize WIN raw12 end\n");
        }
        else
        {
            PRINT("MAIN: No initialize WIN raw12\n");
        }
        // ==================== logiISP driver initialization ===================
        PRINT("MAIN: Initialize logiISP\n");
        init_logiISP_driver( logiIspInstance );
        PRINT("MAIN: Initialize logiISP end\n");

        // ===============  HW configuration raw12 8Mpix sensor ====================
        if (1)
        {

            PRINT("MAIN: Initialize raw12 8Mpix camera\n");
            init_hwConfig(plfConfRaw12Path.c_str());
            PRINT("MAIN: Initialize raw12 8Mpix camera end\n");
        }
        else
        {
            PRINT("MAIN: No initialize raw12 8Mpix camera\n");
        }
    }

    // ================ init MIPI PPI ======================    
    #if defined(DEF_IWAVE) || defined(DEF_PPI_IWAVE_CAMS)  // FPM TPG PPI or VIP cameras PPI
        PRINT("MAIN: Initialize mipi PPI \n");
        ut::initMipiPpi(mipiPpiAddress, mipiPpiReset, mipiPpiEnable);
        PRINT("MAIN: Initialize mipi PPI end\n");
    #endif
#else

// ================== HW configuration yuv422 2Mpix sensor =================
    if (UserConfig::getInstance().USE_2MPIX())
    {
        if (! ut::fileExists(plfConfYuv422Path))
        {
            ERROR_PRINT("MAIN: File not found: %s \n", plfConfYuv422Path.c_str());
            return 1;
        }

        if (1)
        {
            PRINT("MAIN: Initialize WIN yuv422\n");
            ut::initRegisters(winYuv422BaseAddress, winYuv422RegValues);
            PRINT("MAIN: Initialize WIN yuv422 end\n");
        }
        else
        {
            PRINT("MAIN: No initialize WIN yuv422\n");
        }
        PRINT("MAIN: Initialize yuv422 2Mpix camera\n");
        init_hwConfig(plfConfYuv422Path.c_str());
        PRINT("MAIN: Initialize yuv422 2Mpix camera end\n");
    }
    // if 
    
    // ================== HW configuration raw12 8Mpix sensor =================
    if (UserConfig::getInstance().USE_8MPIX())
    {
        if (! ut::fileExists(plfConfRaw12Path))
        {
            ERROR_PRINT("MAIN: File not found: %s \n", plfConfRaw12Path.c_str());
            return 1;
        }
        if (1)
        {
            PRINT("MAIN: Initialize WIN raw12\n");
            ut::initRegisters(winRaw12BaseAddress, winRaw12RegValues);
            PRINT("MAIN: Initialize WIN raw12 end\n");
        }
        else
        {
            PRINT("MAIN: No initialize WIN raw12\n");
        }
        // ==================== logiISP driver initialization ===================
        PRINT("MAIN: Initialize logiISP\n");
        init_logiISP_driver( logiIspInstance );
        PRINT("MAIN: Initialize logiISP end\n");

        // ===============  HW configuration raw12 8Mpix sensor ====================

        PRINT("MAIN: Initialize raw12 8Mpix camera\n");
        init_hwConfig(plfConfRaw12Path.c_str());
        PRINT("MAIN: Initialize raw12 8Mpix camera end\n");
    }

#endif
    // =========== Run video checker ================
    //video_checker_init(nullptr);
#ifdef DEF_USE_APP_FOR_ERR_CHK_TESTS_ONLY
    for (;;)
    {
        using namespace std::chrono_literals;
        std::this_thread::sleep_for(1000s);
    }
#endif
  // =========== Run video checker ================
  //video_checker_loop();

 // ============ Initialize GStreamer =============
 // Must be called exactly once in a single process.
  gst_init(nullptr, nullptr);
  xylon_vec_lib_init(nullptr);
  xylon_vec_reset();
  xylon_vec_show(XYLON_VEC_CHANNEL_1|XYLON_VEC_CHANNEL_2);
  return 0;
}

int xylon_deinit()
{
  // Stop all the video channels.
  xylon_vec_reset();
  xylon_vec_lib_deinit();
  return 0;

}

