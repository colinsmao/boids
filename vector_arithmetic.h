#ifndef BOIDS__VECTOR_ARITHMETIC_H_
#define BOIDS__VECTOR_ARITHMETIC_H_

#include <array>

namespace vec {

inline const unsigned int NDIMS = 2;

template<class T>
void clear(std::array<T, NDIMS> &v, T clear_value = 0) {
    std::fill(v.begin(), v.end(), clear_value);
}

template<class T>
void set_scale(std::array<T, NDIMS> &v, std::array<T, NDIMS> &w, T scale = 1) {
    for (int i = 0; i < NDIMS; i++) { v[i] = scale * w[i]; }
}

template<class T>
void scale(std::array<T, NDIMS> &v, T scale = 1) {
    for (T &i : v) { i *= scale; }
}

template<class T>
void add(std::array<T, NDIMS> &v, std::array<T, NDIMS> &w) {
    for (int i = 0; i < NDIMS; i++) { v[i] += w[i]; }
}

template<class T>
void add_scale(std::array<T, NDIMS> &v, std::array<T, NDIMS> &w, T scale = 1) {
    for (int i = 0; i < NDIMS; i++) { v[i] += scale * w[i]; }
}

//template<class T>
//void add(std::array<T, NDIMS> &v, std::initializer_list<std::array<T, NDIMS>> ws) {
//    for (std::array<T, NDIMS> w : ws) {
//        for (int i = 0; i < std::min(v.size(), w.size()); i++) { v[i] += w[i]; }
//    }
//}

template<class T>
void subtract(std::array<T, NDIMS> &v, std::array<T, NDIMS> &w) {
    for (int i = 0; i < NDIMS; i++) { v[i] -= w[i]; }
}

template<class T>
void clamp(std::array<T, NDIMS> &v, float min, float max) {
    for (int i = 0; i < NDIMS; i++) {
        if (v[i] < min) { v[i] = min; }
        if (v[i] > max) { v[i] = max; }
    }
}

template<class T>
T length_squared(std::array<T, NDIMS> &v) {
    T length = 0;
    for (T &i : v) { length += std::pow(i, 2); }
    return length;
}

template<class T>
T length(std::array<T, NDIMS> &v) {
    return std::sqrt(length_squared(v));
}

} // end namespace

#endif //BOIDS__VECTOR_ARITHMETIC_H_
