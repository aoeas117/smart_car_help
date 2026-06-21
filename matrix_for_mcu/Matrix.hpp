#ifndef MATRIX_FOR_MCU_MATRIX_HPP_
#define MATRIX_FOR_MCU_MATRIX_HPP_

#include <cstdio>
#include <cstring>
#include <cstdlib>

namespace matrix
{

typedef std::size_t size_t;

// 前向声明各类型
template <typename Type, size_t M>
class Vector;

template <typename Type, size_t M, size_t N>
class Matrix;

template <typename Type, size_t P, size_t Q, size_t M, size_t N>
class Slice;

template <typename Type, size_t M, size_t N>
class Matrix
{
    Type _data[M][N] {};

public:

    /**
     * 构造函数定义
     */
    Matrix() = default;

    // 通过一维数组构造
    explicit Matrix(const Type data_[M*N])
    {
        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                _data[i][j] = data_[N*i + j];
            }
        }
    }

    // 通过二维数组构造
    explicit Matrix(const Type data_[M][N])
    {
        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                _data[i][j] = data_[i][j];
            }
        }
    }

    // 通过相同规格矩阵构造
    Matrix(const Matrix& other)
    {
        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                _data[i][j] = other(i,j);
            }
        }
    }

    // 通过特定规格片段构造
    template <size_t P, size_t Q>
    Matrix(const Slice<Type, M, N, P, Q>& in_slice)
    {
        Matrix<Type, M, N>& self = *this;
        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                self(i,j) = in_slice(i,j);
            }
        }
    }

    /**
     * 成员访问操作
     */
    // 常量对象访问使用（确保常量正确性）
    inline const Type& operator()(size_t i, size_t j) const
    {
        //! 需处理访问越界
        return _data[i][j];
    }

    // 铺铜对象访问使用（非常量编译器会优先调用）
    inline Type& operator()(size_t i, size_t j)
    {
        return _data[i][j];
    }

    // 矩阵赋值操作
    Matrix<Type, M, N>& operator= (const Matrix<Type, M, N>&other)
    {
        if(this != &other) {
            Matrix<Type, M, N> &self = *this;
            for(size_t i = 0; i < M; i++) {
                for(size_t j = 0; j < N; j++) {
                    self(i,j) = other(i,j);
                }
            }
        }
        return (*this);
    }

    // 拷贝至数组
    void copyTo(Type dst[M*N]) const
    {
        const Matrix<Type, M, N>& self = *this;
        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                dst[N*i + j] = self(i,j);
            }
        }
    }

    // 以列为主拷贝至数组
    void copyToColumnMajor(Type dst[M*N]) const
    {
        const Matrix<Type, M, N>& self = *this;

        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                dst[i+(j*M)] = self(i,j);
            }
        }
    }

    /**
     * 矩阵运算操作
     */
    // 重载矩阵加法(M,N + M,N)
    Matrix<Type, M, N> operator+(const Matrix<Type, M, N>& other) const
    {
        Matrix<Type, M, N> res;
        const Matrix<Type, M, N>& self = *this;

        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                res(i, j) = self(i, j) + other(i, j);
            }
        }

        return res;
    }

    // 重载矩阵减法(M,N - M,N)
    Matrix<Type, M, N> operator-(const Matrix<Type, M, N>& other) const
    {
        Matrix<Type, M, N> res;
        const Matrix<Type, M, N>& self = *this;

        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                res(i, j) = self(i, j) - other(i, j);
            }
        }

        return res;
    }

    // 重载负数运算
    Matrix<Type, M, N> operator-() const
    {
        Matrix<Type, M, N> res;
        const Matrix<Type, M, N>& self = *this;

        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                res(i,j)= -self(i,j);
            }
        }

        return res;
    }

    // 重载矩阵乘法(M,N x N,P)
    template<size_t P>
    Matrix<Type, M, P> operator*(const Matrix<Type, N, P>& other) const
    {
        const Matrix<Type, M, N>& self = *this;
        Matrix<Type, M, P> res{};

        for(size_t i = 0; i < M; i++) {
            for(size_t k = 0; k < P; k++) {
                for(size_t j = 0; j < N; j++) {
                    res(i,k) += self(i,j) *other(j,k);
                }
            }
        }

        return res;
    }

    // 重载自加运算
    void operator+=(const Matrix<Type, M, N>& other)
    {
        Matrix<Type, M, N>& self = *this;
        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                self(i,j) += other(i,j);
            }
        }
    }

    // 重载自减运算
    void operator-=(const Matrix<Type, M, N>& other)
    {
        Matrix<Type, M, N>& self = *this;
        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                self(i,j) -= other(i,j);
            }
        }
    }

    // 重载自乘运算
    template <size_t P>
    void operator*=(const Matrix<Type, N, P>& other)
    {
        Matrix<Type, M, N>& self = *this;
        self = self * other;
    }

    // 逐一元素相乘
    Matrix<Type, M, N> emult(const Matrix<Type, M, N>& other) const
    {
        Matrix<Type, M, N> res;
        const Matrix<Type, M, N>& self = *this;

        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                res(i,j) = self(i,j)*other(i,j);
            }
        }

        return res;
    }

    // 逐一元素相除
    Matrix<Type, M, N> edivide(const Matrix<Type, M, N>& other) const
    {
        Matrix<Type, M, N> res;
        const Matrix<Type, M, N>& self = *this;

        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                res(i,j) = self(i,j)/other(i,j);
            }
        }

        return res;
    }

    /**
     * 标量运算操作
     */
    // 标量加法
    Matrix<Type, M, N> operator+(Type scalar) const
    {
        Matrix<Type, M, N> res;
        const Matrix<Type, M, N>& self = *this;

        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                res(i,j) = self(i,j) + scalar;
            }
        }

        return res;
    }

    // 标量减法
    Matrix<Type, M, N> operator-(Type scalar) const
    {
        Matrix<Type, M, N> res;
        const Matrix<Type, M, N>& self = *this;

        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                res(i,j) = self(i,j) - scalar;
            }
        }

        return res;
    }

    // 标量乘法
    Matrix<Type, M, N> operator*(Type scalar) const
    {
        Matrix<Type, M, N> res;
        const Matrix<Type, M, N>& self = *this;

        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                res(i,j) = self(i,j) * scalar;
            }
        }

        return res;
    }

    // 标量除法
    Matrix<Type, M, N> operator/(Type scalar) const
    {
        Matrix<Type, M, N> res;
        const Matrix<Type, M, N>& self = *this;

        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                res(i,j) = self(i,j) / scalar;
            }
        }

        return res;
    }

    // 标量加法（自加）
    void operator+=(Type scalar)
    {
        Matrix<Type, M, N>& self = *this;

        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                self(i,j) += scalar;
            }
        }
    }

    // 标量减法（自减）
    void operator-=(Type scalar)
    {
        Matrix<Type, M, N>& self = *this;

        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                self(i,j) -= scalar;
            }
        }
    }

    // 标量乘法（自乘）
    void operator*=(Type scalar)
    {
        Matrix<Type, M, N>& self = *this;

        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                self(i,j) *= scalar;
            }
        }
    }

    // 标量除法（自除）
    void operator/=(Type scalar)
    {
        Matrix<Type, M, N>& self = *this;

        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                self(i,j) /= scalar;
            }
        }
    }

    // 重载等于
    bool operator==(const Matrix<Type, M, N>& other) const
    {
        return isEqual(*this,other);
    }

    bool operator!=(const Matrix<Type, M, N>& other) const
    {
        return !isEqual(*this,other);
    }

    /**
     * 其他功能
     */
    // 编辑矩阵字符串
    void write_string(char* buf, size_t n) const
    {
        buf[0] = '\0';
        const Matrix<Type, M, N>& self = *this;

        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                std::snprintf(buf + std::strlen(buf), n - std::strlen(buf), "\t%8.8g", double(self(i,j)));
            }
            std::snprintf(buf + std::strlen(buf), n - std::strlen(buf), "\n");
        }
    }

    // 打印字符串
    void print() const
    {
        // tab + point + 8digits + 4 scientific notation chars
        static const size_t n = 15*M*N + M + 1;
        char* buf = new char[n];
        write_string(buf,n);
        std::printf("%s\n",buf);
        delete[] buf;
    }

    /**
     * 矩阵变换
     */
    // 转置变换
    Matrix<Type, N, M> transpose() const
    {
        Matrix<Type, N, M> res;
        const Matrix<Type, M, N>& self = *this;

        for(size_t i = 0; i < M; i++) {
            for(size_t j = 0; j < N; j++) {
                res(j,i) = self(i,j);
            }
        }

        return res;
    }

    // 转置变换（便携操作）
    inline Matrix<Type, M, N> T() const
    {
        return transpose();
    }

    // 切片操作


};

}


#endif /* MATRIX_FOR_MCU_MATRIX_HPP_ */
