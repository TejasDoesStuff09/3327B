#pragma once


#include <vector>
#include "recorder.hpp"


class Fitter {
    
public:

    Fitter(const std::vector<Sample>& samples) : samples_(samples){}

private:

    std::vector<Sample> samples_; //member that is initialized in constructor

    enum paramIndices {
        A=0,
        B=1,
        C=2,
        D=3     //So that the compiler sees me write something like matrix[A][0] as matrix[0][0]

    };
};







