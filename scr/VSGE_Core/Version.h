#ifndef VERSION_H
#define VERSION_H
#include "BasicHeaders.h"
#define APP_VERSION_MAJOR 0
#define APP_VERSION_MINOR 0
#define APP_VERSION_PATCH 0

#define STRING_TMP(x) #x
#define STRING(x) STRING_TMP(x)

#define APP_VERSION_STRING \
STRING(APP_VERSION_MAJOR) "." \
STRING(APP_VERSION_MINOR) "." \
STRING(APP_VERSION_PATCH)

namespace Version {
	const std::string current = APP_VERSION_STRING;
	static bool GetVersionInfo(const std::string& ver, int& maj, int& min, int& pat) {
		std::string part;
		std::vector<std::string> parts;
		std::stringstream ss(ver);
		while (std::getline(ss, part, '.') && parts.size() <= 3)
			parts.push_back(part);
		if (parts.size() != 3) return false;
		for (const auto& p : parts) {
			if (p.empty())
				return false;
			if (p.length() > 1 && p[0] == '0')
				continue;
			for (char c : p)
				if (!std::isdigit((unsigned char)(c)))
					return false;
		}
		maj = std::stoi(parts[0]);
		min = std::stoi(parts[1]);
		pat = std::stoi(parts[2]);
		return true;
	}
}
#endif