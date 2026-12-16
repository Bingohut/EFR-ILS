#ifndef EFR_ILS_FLATMATRIX_HPP
#define EFR_ILS_FLATMATRIX_HPP

#include <cstddef>
#include <vector>

template <typename T>
class FlatMatrix {
public:
    void resize(size_t n) {

        if (n == n_) return;
        n_ = n;
        data_.assign(n * n, T{});
    }
    bool empty() const { return n_ == 0; }

    struct Row {
        T *p;
        T &operator[](size_t j) { return p[j]; }
    };
    struct CRow {
        const T *p;
        const T &operator[](size_t j) const { return p[j]; }
    };
    Row operator[](size_t i) { return Row{data_.data() + i * n_}; }
    CRow operator[](size_t i) const { return CRow{data_.data() + i * n_}; }

private:
    size_t n_ = 0;
    std::vector<T> data_;
};

#endif 
