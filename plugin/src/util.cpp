#include "util.h"
#include <XPLMCamera.h>
#include "sound.h"

#include <math.h>
#include <stdarg.h>
#include <chrono>

#if LIN
#include <dlfcn.h>
#include <gtk/gtk.h>
#endif

#if APL
#include <dlfcn.h>
#include <CoreFoundation/CoreFoundation.h>
#include <string>
#include <iostream>
#include <sstream>
#include <stdio.h>
#endif

#if APL
//==============================================================
//==============================================================
// Mac specific: this converts file paths from HFS (which we get from the SDK) to Unix (which the OS wants).
// See this for more info:
// http://www.xsquawkbox.net/xpsdk/mediawiki/FilePathsAndMacho
static int ConvertPath(const char * inPath, char * outPath, int outPathMaxLen) {

  CFStringRef inStr = CFStringCreateWithCString(kCFAllocatorDefault, inPath, kCFStringEncodingMacRoman);
  if (inStr == NULL)
    return -1;
  CFURLRef url = CFURLCreateWithFileSystemPath(kCFAllocatorDefault, inStr, kCFURLHFSPathStyle, 0);
  CFStringRef outStr = CFURLCopyFileSystemPath(url, kCFURLPOSIXPathStyle);
  if (!CFStringGetCString(outStr, outPath, outPathMaxLen, kCFURLPOSIXPathStyle))
    return -1;
  CFRelease(outStr);
  CFRelease(url);
  CFRelease(inStr);
  return 0;
}
#endif

//==============================================================
//==============================================================
void buildAssetFilename(char pName[MAX_PATH], const char* pFileName)
{
  char dirchar = *XPLMGetDirectorySeparator();
  XPLMGetPluginInfo(XPLMGetMyID(), NULL, pName, NULL, NULL);
  char* p = pName;
  char* slash = p;
  while (*p)
  {
    if (*p == dirchar) slash = p;
    ++p;
  }
  ++slash;
  *slash = 0;
  strcat(pName, pFileName);

  while (*slash)
  {
    if (*slash == '\\') *slash = dirchar;
    ++slash;
  }
#if APL
  // Convert the path for Mac
  char convertedPath[MAX_PATH];
  if (ConvertPath(pName, convertedPath, sizeof(convertedPath)) == 0)
  {
    strncpy(pName, convertedPath, MAX_PATH);
  }
#endif
}

//==============================================================
//==============================================================
void playSound(const char* pFileName)
{
  char assetName[MAX_PATH];

  buildAssetFilename(assetName, pFileName);

#ifdef USE_OPENAL
  g_sound.play(assetName);
#else
  PlaySound(assetName, NULL, SND_ASYNC);
#endif
}

//==============================================================
//==============================================================
void LOG(const char* fmt, ...)
{
 #ifdef ENABLE_LOG

  va_list args;
  char msg[1024];

  snprintf(msg, 256, "INAVHITL[%ul]: ", GetTickCount());
  size_t hl = strlen(msg);

  va_start(args, fmt);
  vsnprintf(&msg[hl], 1024 - hl, fmt, args);
  va_end(args);
  msg[1023] = 0;

  strcat(msg, "\n");

  XPLMDebugString(msg);
#if IBM
  OutputDebugString(msg);
#endif

#endif
}

//==============================================================
//==============================================================
double toRad(double degree)
{
  return degree / 180 * 3.14159265358979323846;
}

//==============================================================
//==============================================================
float latDistanceM(double lat1, double lon1, double elev1, double lat2, double lon2, double elev2)
{
  double dist;
  dist = sin(toRad(lat1)) * sin(toRad(lat2)) + cos(toRad(lat1)) * cos(toRad(lat2)) * cos(toRad(lon1 - lon2));
  dist = acos(dist);
  //        dist = (6371 * pi * dist) / 180;
  //got dist in radian, no need to change back to degree and convert to rad again.
  dist = 6371000 * dist;
  double dh = elev1 - elev2;
  dist = sqrt(dist*dist + dh * dh);
  return (float)dist;
}

//==============================================================
//==============================================================
void disableBrakes()
{
  //disable parking brakes
  XPLMDataRef df_parkBrake = XPLMFindDataRef("sim/flightmodel/controls/parkbrake");
  if (df_parkBrake != NULL)
  {
    XPLMSetDataf(df_parkBrake, 0);
  }
}


//==============================================================
//==============================================================
// X-Plane's chase camera starts inside the 1.2 m model and keeps whatever rotation the user once gave it: the plugin
// holds the camera itself, behind the model along its heading, until the user picks another view
#define CHASE_BACK_M 5.0f
#define CHASE_UP_M 1.2f
#define CHASE_GROUND_M 0.5f
#define CHASE_HEADING_TAU_S 0.4f
#define CHASE_DELAY_US 500000
static uint64_t chaseAt = 0;
static uint64_t chaseLastUs = 0;
static float chaseHeading = 0.0f;
static XPLMProbeRef chaseProbe = NULL;
static bool chaseHeld = false;
static bool chaseGood = false;
static XPLMCameraPosition_t chaseLast;

static int chaseCamera(XPLMCameraPosition_t* pos, int losingControl, void* refcon)
{
  if (losingControl || pos == NULL)
  {
    chaseHeld = false;
    return 0;
  }
  static XPLMDataRef dfX = XPLMFindDataRef("sim/flightmodel/position/local_x");
  static XPLMDataRef dfY = XPLMFindDataRef("sim/flightmodel/position/local_y");
  static XPLMDataRef dfZ = XPLMFindDataRef("sim/flightmodel/position/local_z");
  static XPLMDataRef dfPsi = XPLMFindDataRef("sim/flightmodel/position/psi");
  const float psi = XPLMGetDataf(dfPsi);
  const float acfX = (float)XPLMGetDatad(dfX);
  const float acfY = (float)XPLMGetDatad(dfY);
  const float acfZ = (float)XPLMGetDatad(dfZ);
  // a flight model gone NaN for a frame must not stay in the camera: the last good view meanwhile
  if (!isfinite(psi) || !isfinite(acfX) || !isfinite(acfY) || !isfinite(acfZ))
  {
    if (!chaseGood)
    {
      chaseHeld = false;
      return 0;
    }
    *pos = chaseLast;
    return 1;
  }
  const uint64_t now = microsNow();
  // the heading smoothed, so the camera does not shake with every yaw correction; the first frame takes it whole
  if (chaseLastUs == 0 || !isfinite(chaseHeading))
  {
    chaseHeading = psi;
  }
  const float k = chaseLastUs ? fminf(1.0f, (now - chaseLastUs) * 1e-6f / CHASE_HEADING_TAU_S) : 1.0f;
  chaseLastUs = now;
  // the short way round, and the camera's heading kept bounded, or the turns of a loiter wind it up
  float d = psi - chaseHeading;
  d -= 360.0f * floorf((d + 180.0f) / 360.0f);
  chaseHeading += k * d;
  chaseHeading -= 360.0f * floorf(chaseHeading / 360.0f);
  const float h = chaseHeading * (float)CONST_PI / 180.0f;
  // OpenGL coordinates: x east, y up, z south
  pos->x = acfX - CHASE_BACK_M * sinf(h);
  pos->y = acfY + CHASE_UP_M;
  pos->z = acfZ + CHASE_BACK_M * cosf(h);
  // over the ground behind the model, a slope rising behind a runway included
  if (chaseProbe == NULL)
  {
    chaseProbe = XPLMCreateProbe(xplm_ProbeY);
  }
  XPLMProbeInfo_t ground;
  ground.structSize = sizeof(ground);
  if (XPLMProbeTerrainXYZ(chaseProbe, pos->x, pos->y, pos->z, &ground) == xplm_ProbeHitTerrain &&
      pos->y < ground.locationY + CHASE_GROUND_M)
  {
    pos->y = ground.locationY + CHASE_GROUND_M;
  }
  pos->pitch = -atan2f(pos->y - acfY, CHASE_BACK_M) * 180.0f / (float)CONST_PI;
  pos->heading = chaseHeading;
  pos->roll = 0.0f;
  pos->zoom = 1.0f;
  chaseLast = *pos;
  chaseGood = true;
  return 1;
}

void releaseView()
{
  chaseAt = 0;
  // the SDK asks not to release a camera this plugin does not hold
  if (chaseHeld)
  {
    XPLMDontControlCamera();
    chaseHeld = false;
  }
  if (chaseProbe != NULL)
  {
    XPLMDestroyProbe(chaseProbe);
    chaseProbe = NULL;
  }
}

void updateView()
{
  if (chaseAt == 0 || microsNow() < chaseAt)
  {
    return;
  }
  chaseAt = 0;
  // a cockpit view the user picked in the meantime stays
  static XPLMDataRef dfExternal = XPLMFindDataRef("sim/graphics/view/view_is_external");
  if (dfExternal != NULL && XPLMGetDatai(dfExternal) == 0)
  {
    return;
  }
  chaseLastUs = 0;
  XPLMControlCamera(xplm_ControlCameraUntilViewChanges, chaseCamera, NULL);
  chaseHeld = true;
}

void setView()
{
  // local build: an external view behind the model instead of the FPV view
  XPLMCommandRef chase = XPLMFindCommand("sim/view/chase");
  if (chase != NULL)
  {
    XPLMCommandOnce(chase);
    // after the view change, or X-Plane takes the camera straight back
    chaseAt = microsNow() + CHASE_DELAY_US;
  }

  XPLMDataRef df_fov = XPLMFindDataRef("sim/graphics/view/field_of_view_deg");
  if (df_fov != NULL)
  {
    XPLMSetDataf(df_fov, 60.0f);
  }

  //disable g load effects
  XPLMDataRef df_gload = XPLMFindDataRef("sim/graphics/settings/dim_gload");
  if (df_gload != NULL)
  {
    XPLMSetDatai(df_gload, 0);
  }
}

//==============================================================
//==============================================================
float clampf(float value, float minValue, float maxValue)
{
  if (value < minValue) value = minValue;
  if (value > maxValue) value = maxValue;
  return value;
}

//==============================================================
//==============================================================
int16_t clampToInt16(float value)
{
  return (int16_t)round(clampf(value, INT16_MIN, INT16_MAX));
}

//==============================================================
//==============================================================
uint64_t microsNow()
{
  return (uint64_t)std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

//==============================================================
//==============================================================
void delayMS(uint32_t valueMS)
{
#if IBM
  Sleep(valueMS);
#elif LIN || APL
  usleep(valueMS*1000);
#endif
}

#if LIN || APL
//==============================================================
//==============================================================
bool IsDebuggerPresent()
{
	return false;
}

#endif

#if LIN
//==============================================================
//==============================================================
uint32_t GetTickCount()
{
  enum
  {
#ifdef CLOCK_BOOTTIME
    boot_time_id = CLOCK_BOOTTIME
#else
    boot_time_id = 7
#endif
  };
  struct timespec spec;
  clock_gettime(boot_time_id, &spec);
  return (uint32_t)(((uint64_t)spec.tv_sec) * 1000 + ((uint64_t)spec.tv_nsec) / 1000000);
}
#elif APL
uint32_t GetTickCount()
{
  struct timespec spec;
  clock_gettime(CLOCK_MONOTONIC, &spec);
  return (uint32_t)(((uint64_t)spec.tv_sec) * 1000 + ((uint64_t)spec.tv_nsec) / 1000000);
}
#endif

#if IBM
//==============================================================
//==============================================================
extern void getClipboardText(char str[1024])
{
  str[0] = 0;

  if (OpenClipboard(NULL))
  {
    const char* clip = (const char*)GetClipboardData(CF_TEXT);
    CloseClipboard();

    if (clip)
    {
      strncpy(str, clip, 1024);
      str[1023] = 0;
    }
  }

}
#endif

#if LIN
//==============================================================
//==============================================================
extern void getClipboardText(char str[1024])
{
  str[0] = 0;

  if (!gtk_init_check(0, NULL))
  {
    LOG("Unable to init GTK");
    return;
  }

  GtkClipboard* clipboard = gtk_clipboard_get(GDK_SELECTION_CLIPBOARD);
  if (clipboard)
  {
    gchar *text = gtk_clipboard_wait_for_text(clipboard);

    if (text)
    {
      strncpy(str, text, 1024);
      str[1023] = 0;
      g_free(text);
    }
  }
}
#endif

#if APL
//==============================================================
//==============================================================
extern void getClipboardText(char str[1024])
{
  memset(str, 0, 1024);

  FILE* pipe = popen("pbpaste", "r");
  if (!pipe) return;

  if (!feof(pipe))
  {
    fgets(str, 1023, pipe);
  }
  pclose(pipe);
}
#endif

//==============================================================
//==============================================================
int smallestPowerOfTwo(int value, int minValue)
{
  if (value < minValue)
  {
    return minValue; 
  }

  if (value < 2)
  {
    return 2;
  }

  int powerOfTwo = 1;
  while (powerOfTwo < value)
  {
    powerOfTwo <<= 1;
  }

  return powerOfTwo;
}

//==============================================================
//==============================================================
//subPath = "assets\\fonts"
std::vector<std::filesystem::path> getFontPaths(const char* subPath, bool directories)  
{
  char dirName[MAX_PATH];
  buildAssetFilename(dirName, subPath);
  std::vector<std::filesystem::path> fontList;
  std::filesystem::path path = std::string(dirName);
  if (std::filesystem::exists(path)) {
    for (auto dirEntry = std::filesystem::recursive_directory_iterator(path); dirEntry != std::filesystem::recursive_directory_iterator(); ++dirEntry) {
      dirEntry.disable_recursion_pending();
      if (dirEntry->is_directory() && directories)
        fontList.push_back(dirEntry->path());
      if (dirEntry->is_regular_file() && !directories)
        fontList.push_back(dirEntry->path());
    }
  }
  return fontList;
}

//==============================================================
//==============================================================
std::string toLower(const std::string& str)
{
  std::string result = str;
  std::transform(result.begin(), result.end(), result.begin(), [](unsigned char c)
  {
    return std::tolower(c);
  });
  return result;
}

//=======================================================
//=======================================================
bool validateIpAddress(const std::string ipAddress)
{
  struct sockaddr_in sa;
#if IBM
  return InetPton(AF_INET, ipAddress.c_str(), &(sa.sin_addr)) == 1;
#else
  int result = inet_pton(AF_INET, ipAddress.c_str(), &(sa.sin_addr));
  return result != 0;
#endif
}

