#ifndef EFR_ILS_SOLUTION_VALIDATION_HPP
#define EFR_ILS_SOLUTION_VALIDATION_HPP

class Solution;
class Data;

namespace SolutionValidation {

bool completeFeasible(const Solution &solution, const Data &data);

bool completeConsistent(const Solution &solution, const Data &data);
}

#endif 
