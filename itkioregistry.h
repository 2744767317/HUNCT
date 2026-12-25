#ifndef ITKIOREGISTRY_H
#define ITKIOREGISTRY_H

// 在调用 rtk::ProjectionsReader / itk::ImageFileWriter 前确保 ITK ImageIO 工厂已注册。
void HnuctEnsureItkImageIORegistered();

#endif // ITKIOREGISTRY_H
