// Web-sim shim for ui/components/navbar.h (the drive UI does not use the legacy navbar).
#pragma once
class Navbar { public: void setSwipeEnabled(bool) {} };
extern Navbar globalNavbar;
