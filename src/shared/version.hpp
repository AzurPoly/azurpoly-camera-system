/*
 * Exposes the product name and build version to native code and to both resource files. build.ps1 generates the
 * included header from version.json so the EXE and DLL report the same version. Macros only: the resource
 * compiler also reads this file.
 */

#pragma once
#include "azp-camera-version.hpp"

/*
 * Shown in the window title, message boxes, the MSFS startup entry and the file properties of the EXE and DLL.
 */
#define AZP_CAMERA_PRODUCT_NAME "AzurPoly Camera System"

/*
 * Generated from version.json by build.ps1.
 */

#define AZP_CAMERA_WIDEN_IMPL(value) L##value
#define AZP_CAMERA_WIDEN(value) AZP_CAMERA_WIDEN_IMPL(value)
#define AZP_CAMERA_VERSION_WIDE AZP_CAMERA_WIDEN(AZP_CAMERA_VERSION)
