#pragma once
class EthernetLink {
public:
    static EthernetLink &instance();
    bool restart(const char *);
};
