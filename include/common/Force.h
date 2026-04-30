#pragma once

class Force {
public:
    virtual void apply() = 0; 
    
    virtual ~Force() {}       
};