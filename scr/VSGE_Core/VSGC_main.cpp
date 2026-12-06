#include "Auto_include.h"

int main(int argc, char** argv) {
    AllocConsole();
    SetConsoleOutputCP(CP_UTF8);
    return ConsoleShell::RunShell(argc, argv);
}