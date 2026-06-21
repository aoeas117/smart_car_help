#include "Matrix.hpp"


void TEST_MATRIX_CONSTRUCTORS()
{
    matrix::Matrix<float,3,3> m1;
    matrix::Matrix<float,3,3> m2;
}

void TEST_MATRIX_ACCESSORS()
{
    float array1[9] = {1,2,3,4,5,6,7,8,9};
    float array2[3][3] = {
            {3,2,1},
            {3,2,1},
            {3,2,1}
    };
    matrix::Matrix<float,3,3> m1(array1);
    matrix::Matrix<float,3,3> m2(array2);

    float a = m1(3,3);
    m2(3,3) = a;
}

void TEST_MATRIX_OPERATOR()
{
    float array1[9] = {1,2,3,4,5,6,7,8,9};
    float array2[3][3] = {
            {3,2,1},
            {3,2,1},
            {3,2,1}
    };
    matrix::Matrix<float,3,3> m1(array1);
    matrix::Matrix<float,3,3> m2(array2);

    m1 = m1+m2;
    m1 = m1-m2;
    m1 = m1*m2;
    m1 = m1.emult(m2);
    m1 = m1.edivide(m2);

    m1 += 1.2;
    m1 /= 2.2;
}
