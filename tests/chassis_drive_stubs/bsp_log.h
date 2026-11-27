#pragma once

void StubLog(const char *format, ...);
#define LOGINFO StubLog
#define LOGWARNING StubLog
#define LOGERROR StubLog
